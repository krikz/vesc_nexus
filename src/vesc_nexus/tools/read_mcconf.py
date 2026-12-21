#!/usr/bin/env python3
"""Прочитать настройки мотора VESC (mc_configuration) по CAN и разобрать их по confgenerator.c прошивки.

Зачем. Режим датчика FOC (без датчиков / холлы / HFI), таблица холлов, порог интерполяции холлов, параметры мотора —
всё это живёт только в самом VESC. 21.12.2026 по ним нашлась причина рывков колёс Rob Box ниже 0,04 м/с
(krikz/rob_box_project#6733): FOC по холлам с `foc_hall_interp_erpm` 150 — ниже порога угол ротора берётся ступенями.

Два шага, потому что разбор зависит от версии прошивки, а на роботе нет сети:

1. ``dump`` — на машине с шиной CAN (Main Pi робота): на каждый VESC по очереди COMM_FW_VERSION и COMM_GET_MCCONF
   кадром CAN_PACKET_PROCESS_SHORT_BUFFER, как VESC Tool. Команд мотору нет. Печатает JSON: версия, плата, сырой
   ответ в hex. Драйвер ros2_control на той же шине работе не мешает: ответы адресованы ID инструмента (--sender)::

       ssh ros2@<Main Pi> 'python3 - dump --ids 49 94 81 124' < read_mcconf.py > mcconf.jsonl

2. ``decode`` — где угодно: разбор по ``confgenerator_serialize_mcconf`` из ``confgenerator.c`` той же версии
   прошивки (https://github.com/vedderb/bldc, метка ``release_<major>_<minor>``; ``dump`` печатает ссылку). Подпись
   конфига сверяется с ``MCCONF_SIGNATURE`` из ``confgenerator.h``, длина — до байта::

       python3 read_mcconf.py decode mcconf.jsonl --confgenerator confgenerator.c --header confgenerator.h \
           --fields foc_sensor_mode foc_hall_interp_erpm 'foc_hall_table[*]'

Значения хранят и сырое число: собрать конфиг обратно (``encode``) можно байт в байт — проверка этого входит в
``decode``. Записи в VESC в инструменте нет.
"""

from __future__ import annotations

import argparse
import fnmatch
import json
import math
import re
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))

import read_app_timeout as can_tool  # noqa: E402  (сокет, сборка ответа, CRC — общие с read_app_timeout)

COMM_FW_VERSION = 0
COMM_GET_MCCONF = 14
SENT_COMMANDS = frozenset({COMM_FW_VERSION, COMM_GET_MCCONF})
SERIALIZER = "confgenerator_serialize_mcconf"

#: mc_foc_sensor_mode из datatypes.h (прошивка 6.x).
FOC_SENSOR_MODES = ("sensorless", "encoder", "hall", "hfi", "hfi_start", "hfi_v2", "hfi_v3", "hfi_v4", "hfi_v5")
MOTOR_TYPES = ("bldc", "dc", "foc")


# ─── Числа прошивки ─────────────────────────────────────────────────────────

def float32_auto_decode(raw: int) -> float:
    """buffer_get_float32_auto."""
    return can_tool.float32_auto(raw)


def float32_auto_encode(number: float) -> int:
    """buffer_append_float32_auto: frexp, мантисса 23 бита, порядок со смещением 126, субнормальные — ноль."""
    if abs(number) < 1.5e-38:
        number = 0.0
    significand, exponent = math.frexp(number)
    significand_abs = abs(significand)
    mantissa = 0
    if significand_abs >= 0.5:
        mantissa = int((significand_abs - 0.5) * 2.0 * 8388608.0)
        exponent += 126
    raw = ((exponent & 0xFF) << 23) | (mantissa & 0x7FFFFF)
    if significand < 0:
        raw |= 1 << 31
    return raw


# ─── Схема сериализации из confgenerator.c ──────────────────────────────────

@dataclass(frozen=True)
class FieldSpec:
    """Одно поле в порядке записи: имя, вид, масштаб (для float16/float32 с масштабом)."""

    name: str
    kind: str  # uint8 | int8 | uint16 | int16 | uint32 | int32 | float32_auto | float16 | float32
    scale: float = 1.0

    @property
    def size(self) -> int:
        return {"uint8": 1, "int8": 1, "uint16": 2, "int16": 2, "uint32": 4, "int32": 4,
                "float32_auto": 4, "float16": 2, "float32": 4}[self.kind]


_INT_RE = re.compile(r"buffer_append_(u?int(?:8|16|32))\(buffer,\s*(.+?),\s*&ind\);")
_F32A_RE = re.compile(r"buffer_append_float32_auto\(buffer,\s*(.+?),\s*&ind\);")
_F16_RE = re.compile(r"buffer_append_float16\(buffer,\s*(.+?),\s*([0-9.eE+-]+),\s*&ind\);")
_F32_RE = re.compile(r"buffer_append_float32\(buffer,\s*(.+?),\s*([0-9.eE+-]+),\s*&ind\);")
_BYTE_RE = re.compile(r"buffer\[ind\+\+\]\s*=\s*(?:\((u?int8)_t\))?\s*(.+?);")


def _name(expression: str) -> str:
    return expression.strip().replace("conf->", "")


def parse_serializer(source: str, function: str = SERIALIZER) -> List[FieldSpec]:
    """Поля функции сериализации в порядке записи. Незнакомая строка с записью в буфер — ошибка, не пропуск."""
    start = source.find(f"int32_t {function}(")
    if start < 0:
        raise ValueError(f"в confgenerator.c нет {function}")
    body_start = source.index("{", start) + 1
    body_end = source.index("return ind;", body_start)
    specs: List[FieldSpec] = []
    for raw_line in source[body_start:body_end].splitlines():
        line = raw_line.strip()
        if not line or line.startswith("//") or line.startswith("int32_t ind"):
            continue
        if match := _INT_RE.fullmatch(line):
            specs.append(FieldSpec(_name(match.group(2)), match.group(1)))
        elif match := _F32A_RE.fullmatch(line):
            specs.append(FieldSpec(_name(match.group(1)), "float32_auto"))
        elif match := _F16_RE.fullmatch(line):
            specs.append(FieldSpec(_name(match.group(1)), "float16", float(match.group(2))))
        elif match := _F32_RE.fullmatch(line):
            specs.append(FieldSpec(_name(match.group(1)), "float32", float(match.group(2))))
        elif match := _BYTE_RE.fullmatch(line):
            specs.append(FieldSpec(_name(match.group(2)), "int8" if match.group(1) == "int8" else "uint8"))
        else:
            raise ValueError(f"{function}: не понимаю строку «{line}»")
    return specs


def signature_from_header(header: str, name: str = "MCCONF_SIGNATURE") -> int:
    match = re.search(rf"#define\s+{name}\s+(\d+)", header)
    if not match:
        raise ValueError(f"в confgenerator.h нет {name}")
    return int(match.group(1))


# ─── Разбор и сборка ────────────────────────────────────────────────────────

@dataclass
class Value:
    """Значение поля: сырое число из буфера и его смысл."""

    raw: int
    value: float


def _read_int(data: bytes, offset: int, size: int, signed: bool) -> int:
    return int.from_bytes(data[offset:offset + size], "big", signed=signed)


def decode(config: bytes, specs: Sequence[FieldSpec]) -> Dict[str, Value]:
    """Сериализованный mc_configuration (без байта команды) → поля. Длина должна сойтись до байта."""
    need = sum(spec.size for spec in specs)
    if len(config) != need:
        raise ValueError(f"длина конфига {len(config)} байт, по confgenerator.c — {need}: версия прошивки не та")
    values: Dict[str, Value] = {}
    offset = 0
    for spec in specs:
        signed = spec.kind in ("int8", "int16", "int32", "float16", "float32")
        raw = _read_int(config, offset, spec.size, signed and spec.kind != "float32_auto")
        if spec.kind == "float32_auto":
            raw = _read_int(config, offset, 4, False)
            value = float32_auto_decode(raw)
        elif spec.kind in ("float16", "float32"):
            value = raw / spec.scale
        else:
            value = float(raw)
        values[spec.name] = Value(raw, value)
        offset += spec.size
    return values


def encode(values: Dict[str, Value], specs: Sequence[FieldSpec]) -> bytes:
    """Обратно в буфер из сырых чисел — байт в байт с прошивкой для неизменённых полей."""
    out = bytearray()
    for spec in specs:
        raw = values[spec.name].raw
        signed = spec.kind in ("int8", "int16", "int32", "float16", "float32")
        out += int(raw).to_bytes(spec.size, "big", signed=signed)
    return bytes(out)


def with_value(spec: FieldSpec, number: float) -> Value:
    """Новое значение поля, закодированное так же, как это делает прошивка (обрезка к нулю у масштабных)."""
    if spec.kind == "float32_auto":
        raw = float32_auto_encode(number)
        return Value(raw, float32_auto_decode(raw))
    if spec.kind in ("float16", "float32"):
        raw = int(number * spec.scale)  # (int16_t)(number * scale) в C — обрезка к нулю
        return Value(raw, raw / spec.scale)
    raw = int(number)
    return Value(raw, float(raw))


def parse_fw_version(payload: bytes) -> dict:
    """Ответ COMM_FW_VERSION: команда, major, minor, имя платы (строка до нуля), UUID 12 байт."""
    if len(payload) < 3 or payload[0] != COMM_FW_VERSION:
        raise ValueError(f"не ответ COMM_FW_VERSION: {payload[:4].hex()}")
    major, minor = payload[1], payload[2]
    end = payload.find(b"\x00", 3)
    hw = payload[3:end].decode("ascii", "replace") if end > 0 else ""
    uuid = payload[end + 1:end + 13].hex() if end > 0 else ""
    return {"major": major, "minor": minor, "hw": hw, "uuid": uuid,
            "confgenerator": f"https://raw.githubusercontent.com/vedderb/bldc/release_{major}_{minor:02d}/confgenerator.c"}


# ─── Шина ───────────────────────────────────────────────────────────────────

def request_frame(vesc_id: int, command: int, sender_id: int = can_tool.DEFAULT_SENDER_ID) -> Tuple[int, bytes]:
    """Кадр запроса: (can_id без EFF, данные). Только команды чтения."""
    if command not in SENT_COMMANDS:
        raise ValueError(f"команда {command} не из чтения")
    if vesc_id == sender_id:
        raise ValueError("ID инструмента совпадает с ID опрашиваемого VESC")
    return (can_tool.make_can_id(can_tool.CAN_PACKET_PROCESS_SHORT_BUFFER, vesc_id),
            bytes([sender_id, can_tool.PROCESS_AND_REPLY, command]))


def ask(sock, vesc_id: int, command: int, sender_id: int, timeout_s: float) -> Optional[bytes]:
    can_id, data = request_frame(vesc_id, command, sender_id)
    sock.send(can_tool.CAN_FRAME.pack(can_id | can_tool.CAN_EFF_FLAG, len(data), data.ljust(8, b"\x00")))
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


def dump(ids: Iterable[int], iface: str, sender_id: int, timeout_s: float, attempts: int = 3) -> int:
    failed = 0
    with can_tool.open_socket(iface, sender_id) as sock:
        for vesc_id in ids:
            result: dict = {"id": vesc_id}
            fw = ask(sock, vesc_id, COMM_FW_VERSION, sender_id, timeout_s)
            result["fw"] = parse_fw_version(fw) if fw else {"error": "нет ответа"}
            config = None
            for _ in range(attempts):  # длинный ответ (~480 байт, ~70 кадров) иногда теряет кадр на MCP2515
                config = ask(sock, vesc_id, COMM_GET_MCCONF, sender_id, timeout_s * 3)
                if config:
                    break
                time.sleep(0.2)
            if config:
                result["mcconf_hex"] = config[1:].hex()
            else:
                result["mcconf_error"] = "нет ответа"
                failed += 1
            print(json.dumps(result, ensure_ascii=False), flush=True)
    return 1 if failed else 0


# ─── Командная строка ───────────────────────────────────────────────────────

def _pick(values: Dict[str, Value], patterns: Sequence[str]) -> Dict[str, Value]:
    if not patterns:
        return values
    return {name: value for name, value in values.items()
            if any(fnmatch.fnmatchcase(name, pattern) for pattern in patterns)}


def _human(name: str, value: Value):
    if name == "foc_sensor_mode" and 0 <= value.raw < len(FOC_SENSOR_MODES):
        return f"{value.raw} ({FOC_SENSOR_MODES[value.raw]})"
    if name == "motor_type" and 0 <= value.raw < len(MOTOR_TYPES):
        return f"{value.raw} ({MOTOR_TYPES[value.raw]})"
    return float(f"{value.value:.7g}")  # 7 значащих: float32 точнее не хранит


def run_decode(args) -> int:
    specs = parse_serializer(Path(args.confgenerator).read_text(encoding="utf-8"))
    signature = signature_from_header(Path(args.header).read_text(encoding="utf-8")) if args.header else None
    status = 0
    for line in Path(args.dump).read_text(encoding="utf-8").splitlines():
        if not line.strip().startswith("{"):
            continue
        record = json.loads(line)
        if "mcconf_hex" not in record:
            print(json.dumps({"id": record.get("id"), "error": record.get("mcconf_error", "нет конфига")}, ensure_ascii=False))
            status = 1
            continue
        config = bytes.fromhex(record["mcconf_hex"])
        values = decode(config, specs)
        if encode(values, specs) != config:
            raise AssertionError(f"VESC {record['id']}: сборка обратно не совпала с ответом")
        first = specs[0].name
        if signature is not None and values[first].raw != signature:
            raise ValueError(f"VESC {record['id']}: подпись {values[first].raw} ≠ {signature}: confgenerator не той версии")
        out = {"id": record.get("id"), "fw": record.get("fw"),
               "fields": {name: _human(name, value) for name, value in _pick(values, args.fields).items()}}
        print(json.dumps(out, ensure_ascii=False), flush=True)
    return status


def main(argv: Optional[Iterable[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    dump_parser = sub.add_parser("dump", help="запросить версию и mcconf по CAN (Main Pi)")
    dump_parser.add_argument("--iface", default="can0")
    dump_parser.add_argument("--ids", type=int, nargs="+", required=True, help="ID VESC (робот: 49 94 81 124)")
    dump_parser.add_argument("--sender", type=int, default=can_tool.DEFAULT_SENDER_ID)
    dump_parser.add_argument("--timeout", type=float, default=1.0, help="ожидание ответа на версию, с (конфиг — втрое)")
    decode_parser = sub.add_parser("decode", help="разобрать вывод dump по confgenerator.c")
    decode_parser.add_argument("dump", help="файл с выводом dump (JSON по строке на VESC)")
    decode_parser.add_argument("--confgenerator", required=True, help="confgenerator.c той же версии прошивки")
    decode_parser.add_argument("--header", help="confgenerator.h: сверить подпись MCCONF_SIGNATURE")
    decode_parser.add_argument("--fields", nargs="*", default=[], help="какие поля печатать (шаблоны fnmatch)")
    args = parser.parse_args(list(argv) if argv is not None else None)
    if args.command == "dump":
        return dump(args.ids, args.iface, args.sender, args.timeout)
    return run_decode(args)


if __name__ == "__main__":
    sys.exit(main())
