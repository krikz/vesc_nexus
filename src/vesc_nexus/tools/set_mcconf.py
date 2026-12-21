#!/usr/bin/env python3
"""Записать поля mc_configuration в VESC по CAN (COMM_SET_MCCONF) — с копией, сверкой до и после. ЗАПИСЬ ВО ФЛЕШ.

Только по явному слову владельца робота: настройка мотора меняет то, как VESC крутит колесо. По умолчанию — сухой
прогон: прочитать, разобрать, показать, какие байты изменятся, и ничего не отправлять. Запись — с ``--confirm``.

Порядок на каждый VESC:

1. прочитать конфиг (``COMM_GET_MCCONF``) и дописать его в ``--backup`` (JSON по строке; формат ``read_mcconf.py dump``,
   годится и для ``read_mcconf.py decode``, и для отката этим же инструментом через ``--restore``);
2. разобрать по ``confgenerator.c`` той же прошивки (подпись, длина, сборка обратно байт в байт — иначе отказ);
3. сверить нынешние значения полей с ``--expect`` (не то — VESC пропускается, ничего не пишется);
4. поменять поля и убедиться, что изменились только их байты;
5. отправить ``COMM_SET_MCCONF`` длинным буфером — FILL_RX_BUFFER / FILL_RX_BUFFER_LONG и PROCESS_RX_BUFFER с длиной
   и CRC16, как ``comm_can_send_buffer`` прошивки; недошедший кадр — CRC не сойдётся, VESC буфер отбросит;
6. дождаться подтверждения и прочитать конфиг снова: поля новые, остальные сырые значения те же (кроме тех, что
   прошивка перемеряет сама, — они перечисляются).

Пока VESC применяет настройку, его статусы могут замолчать на ~0,1 с — сторож статусов vesc_nexus даст стоп всем
колёсам на 0,5 с. Писать, когда колёса стоят::

    ssh ros2@<Main Pi> 'cd tools && python3 set_mcconf.py --ids 49 --set foc_hall_interp_erpm=50 \
        --expect foc_hall_interp_erpm=150 --confgenerator confgenerator.c --header confgenerator.h \
        --backup mcconf_backup.jsonl'            # сухой прогон; с --confirm — запись

Откат из копии: ``--restore mcconf_backup.jsonl --confirm`` — для каждого ID берётся первая запись файла.
"""

from __future__ import annotations

import argparse
import json
import socket
import sys
import time
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))

import read_app_timeout as can_tool  # noqa: E402
import read_mcconf as mc  # noqa: E402

COMM_SET_MCCONF = 13
FRAME_GAP_S = 0.0015  # MCP2515 и очередь SocketCAN: ~75 кадров подряд без пауз иногда дают ENOBUFS


def long_buffer_frames(vesc_id: int, sender_id: int, payload: bytes) -> List[Tuple[int, bytes]]:
    """comm_can_send_buffer(vesc_id, payload, len, send=0) прошивки: (can_id без EFF, данные)."""
    frames: List[Tuple[int, bytes]] = []
    end_a = 0
    for offset in range(0, len(payload), 7):
        if offset > 255:
            break
        end_a = offset + 7
        frames.append((can_tool.make_can_id(can_tool.CAN_PACKET_FILL_RX_BUFFER, vesc_id),
                       bytes([offset]) + payload[offset:offset + 7]))
    for offset in range(end_a, len(payload), 6):
        frames.append((can_tool.make_can_id(can_tool.CAN_PACKET_FILL_RX_BUFFER_LONG, vesc_id),
                       bytes([offset >> 8, offset & 0xFF]) + payload[offset:offset + 6]))
    crc = can_tool.crc16(payload)
    frames.append((can_tool.make_can_id(can_tool.CAN_PACKET_PROCESS_RX_BUFFER, vesc_id),
                   bytes([sender_id, can_tool.PROCESS_AND_REPLY, len(payload) >> 8, len(payload) & 0xFF,
                          crc >> 8, crc & 0xFF])))
    return frames


def parse_assignments(items: Sequence[str]) -> Dict[str, float]:
    result: Dict[str, float] = {}
    for item in items:
        name, sep, value = item.partition("=")
        if not sep or not name:
            raise ValueError(f"нужно поле=число, получено «{item}»")
        result[name.strip()] = float(value)
    return result


def plan_change(config: bytes, specs: Sequence[mc.FieldSpec], signature: int, new: Dict[str, float],
                expect: Dict[str, float]) -> Tuple[bytes, Dict[str, Tuple[float, float]], List[int]]:
    """Новый конфиг, (было, станет) по полям и номера изменившихся байт. Любое несоответствие — ValueError."""
    values = mc.decode(config, specs)
    if mc.encode(values, specs) != config:
        raise ValueError("конфиг не собирается обратно байт в байт — confgenerator.c не той версии")
    if values[specs[0].name].raw != signature:
        raise ValueError(f"подпись {values[specs[0].name].raw} ≠ {signature}")
    by_name = {spec.name: spec for spec in specs}
    for name in list(new) + list(expect):
        if name not in by_name:
            raise ValueError(f"поля {name} нет в mc_configuration этой прошивки")
    for name, value in expect.items():
        now = values[name].value
        if abs(now - value) > 1e-6 * max(1.0, abs(value)):
            raise ValueError(f"{name} сейчас {now}, ждали {value}")
    changes = {}
    for name, value in new.items():
        old = values[name].value
        values[name] = mc.with_value(by_name[name], value)
        changes[name] = (old, values[name].value)
    after = mc.encode(values, specs)
    changed = [index for index in range(len(config)) if config[index] != after[index]]
    allowed = sum(by_name[name].size for name in new)
    if len(changed) > allowed:
        raise ValueError(f"изменилось {len(changed)} байт, а у полей их {allowed}")
    return after, changes, changed


def send_frames(sock, frames: Iterable[Tuple[int, bytes]]) -> None:
    for can_id, data in frames:
        packed = can_tool.CAN_FRAME.pack(can_id | can_tool.CAN_EFF_FLAG, len(data), data.ljust(8, b"\x00"))
        for _ in range(100):
            try:
                sock.send(packed)
                break
            except OSError:  # ENOBUFS: очередь передатчика полна
                time.sleep(0.002)
        else:
            raise RuntimeError("кадр не ушёл в шину за 0,2 с")
        time.sleep(FRAME_GAP_S)


def wait_reply(sock, sender_id: int, command: int, timeout_s: float) -> Optional[bytes]:
    assembler = can_tool.Reassembler(sender_id)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        sock.settimeout(max(0.01, deadline - time.monotonic()))
        try:
            raw = sock.recv(can_tool.CAN_FRAME.size)
        except socket.timeout:
            break
        frame_id, length, frame_data = can_tool.CAN_FRAME.unpack(raw)
        reply = assembler.feed(frame_id, frame_data[:length])
        if reply is not None and reply.payload[:1] == bytes([command]):
            return reply.payload
    return None


def read_config(sock, vesc_id: int, sender_id: int, attempts: int = 4) -> Optional[bytes]:
    for _ in range(attempts):
        payload = mc.ask(sock, vesc_id, mc.COMM_GET_MCCONF, sender_id, 3.0)
        if payload:
            return payload[1:]
        time.sleep(0.2)
    return None


def restore_targets(path: str) -> Dict[int, bytes]:
    """Первая запись каждого ID в файле копии — конфиг до первой записи."""
    targets: Dict[int, bytes] = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.strip().startswith("{"):
            record = json.loads(line)
            if "mcconf_hex" in record and record["id"] not in targets:
                targets[record["id"]] = bytes.fromhex(record["mcconf_hex"])
    return targets


def main(argv: Optional[Iterable[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--iface", default="can0")
    parser.add_argument("--ids", type=int, nargs="+", required=True)
    parser.add_argument("--sender", type=int, default=can_tool.DEFAULT_SENDER_ID)
    parser.add_argument("--set", dest="assign", nargs="*", default=[], help="поле=число, сколько угодно")
    parser.add_argument("--expect", nargs="*", default=[], help="поле=число: что должно стоять сейчас")
    parser.add_argument("--restore", help="файл копии: записать конфиг оттуда целиком")
    parser.add_argument("--confgenerator", required=True)
    parser.add_argument("--header", required=True)
    parser.add_argument("--backup", required=True, help="куда дописать конфиг, прочитанный перед записью")
    parser.add_argument("--confirm", action="store_true", help="без него — сухой прогон")
    args = parser.parse_args(list(argv) if argv is not None else None)

    if bool(args.assign) == bool(args.restore):
        parser.error("нужно ровно одно: --set или --restore")
    specs = mc.parse_serializer(Path(args.confgenerator).read_text(encoding="utf-8"))
    signature = mc.signature_from_header(Path(args.header).read_text(encoding="utf-8"))
    new = parse_assignments(args.assign)
    expect = parse_assignments(args.expect)
    restore = restore_targets(args.restore) if args.restore else {}
    status = 0
    with can_tool.open_socket(args.iface, args.sender) as sock:
        for vesc_id in args.ids:
            result: dict = {"id": vesc_id}
            before = read_config(sock, vesc_id, args.sender)
            if before is None:
                print(json.dumps({**result, "error": "конфиг не прочитан"}, ensure_ascii=False), flush=True)
                status = 1
                continue
            with open(args.backup, "a", encoding="utf-8") as backup:
                backup.write(json.dumps({"id": vesc_id, "time": time.time(), "mcconf_hex": before.hex()}) + "\n")
            try:
                if restore:
                    if vesc_id not in restore:
                        raise ValueError("в файле копии нет этого VESC")
                    after = restore[vesc_id]
                    before_values = mc.decode(before, specs)
                    after_values = mc.decode(after, specs)  # та же прошивка: длина и разбор
                    if after_values[specs[0].name].raw != signature:
                        raise ValueError("подпись копии не та")
                    changes = {name: (before_values[name].value, after_values[name].value)
                               for name in after_values if before_values[name].raw != after_values[name].raw}
                    changed = [i for i in range(len(before)) if before[i] != after[i]]
                else:
                    after, changes, changed = plan_change(before, specs, signature, new, expect)
            except ValueError as error:
                print(json.dumps({**result, "error": str(error)}, ensure_ascii=False), flush=True)
                status = 1
                continue
            result.update({"changes": {name: list(pair) for name, pair in changes.items()}, "changed_bytes": len(changed)})
            if not args.confirm:
                print(json.dumps({**result, "dry_run": True}, ensure_ascii=False), flush=True)
                continue
            send_frames(sock, long_buffer_frames(vesc_id, args.sender, bytes([COMM_SET_MCCONF]) + after))
            result["ack"] = wait_reply(sock, args.sender, COMM_SET_MCCONF, 3.0) is not None
            time.sleep(0.5)
            readback = read_config(sock, vesc_id, args.sender)
            if readback is None:
                result["error"] = "после записи конфиг не прочитан"
                status = 1
            else:
                wanted = mc.decode(after, specs)
                got = mc.decode(readback, specs)
                result["differs_from_written"] = [name for name in wanted if wanted[name].raw != got[name].raw]
                if any(name in changes for name in result["differs_from_written"]):
                    result["error"] = "записанное значение не встало"
                    status = 1
            print(json.dumps(result, ensure_ascii=False), flush=True)
            time.sleep(0.3)
    return status


if __name__ == "__main__":
    sys.exit(main())
