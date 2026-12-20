#!/usr/bin/env python3
"""Прочитать таймаут команд в прошивке VESC (app_configuration: timeout_msec, timeout_brake_current) по CAN.

Зачем. Драйвер ros2_control (vesc_nexus) через command_timeout после последней ненулевой команды перестаёт слать кадры
и полагается на таймаут прошивки: VESC сам отпускает мотор. Если процесс драйвера умер посреди ненулевой команды,
колесо крутится до таймаута прошивки, а при timeout_msec = 0 таймаута нет вовсе. Значение живёт только в самом VESC.

Что отправляет. На каждый VESC по очереди — один кадр CAN_PACKET_PROCESS_SHORT_BUFFER с COMM_GET_APPCONF: запрос
настроек, как у VESC Tool. Команд скорости, тока, duty и позиции нет: отправляется только пакет 8. Ответ VESC
собирается из FILL_RX_BUFFER / FILL_RX_BUFFER_LONG и PROCESS_RX_BUFFER (длина и CRC16), из него читаются первые
поля app_configuration: controller_id (сверка с опрошенным ID), timeout_msec, timeout_brake_current.

Без python-can: сырой сокет SocketCAN из стандартной библиотеки, поэтому годится python3 самой Main Pi::

    ssh ros2@<Main Pi> 'python3 - --ids 49 94 81 124' < read_app_timeout.py
    python3 read_app_timeout.py --dry-run --ids 49      # показать кадр запроса, ничего не отправлять

Драйвер ros2_control на той же шине работе не мешает: ответы адресованы ID этого инструмента (--sender), а кадры
с чужим ID драйвер пропускает. Печатает JSON на VESC; код выхода 1, если хоть один не ответил.
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import time
from dataclasses import dataclass, field
from typing import Iterable, List, Optional, Tuple

CAN_EFF_FLAG = 0x80000000
CAN_EFF_MASK = 0x1FFFFFFF
CAN_FRAME = struct.Struct("=IB3x8s")

# Пакеты VESC по CAN (datatypes.h, CAN_PACKET_ID). Команды мотору (0–4) этот инструмент не шлёт никогда.
CAN_PACKET_FILL_RX_BUFFER = 5
CAN_PACKET_FILL_RX_BUFFER_LONG = 6
CAN_PACKET_PROCESS_RX_BUFFER = 7
CAN_PACKET_PROCESS_SHORT_BUFFER = 8
SENT_PACKETS = frozenset({CAN_PACKET_PROCESS_SHORT_BUFFER})

COMM_GET_APPCONF = 17
# PROCESS_SHORT_BUFFER: второй байт — что сделать с командой. 0 — выполнить и отправить ответ отправителю.
PROCESS_AND_REPLY = 0
DEFAULT_SENDER_ID = 253


def make_can_id(packet_id: int, destination: int) -> int:
    if not 0 <= destination <= 254:
        raise ValueError(f"ID на шине VESC — 0..254, получено {destination}")
    return (packet_id << 8) | destination


def request_frame(vesc_id: int, sender_id: int = DEFAULT_SENDER_ID) -> Tuple[int, bytes]:
    """Кадр запроса настроек: (can_id без флага EFF, данные)."""
    if not 0 <= sender_id <= 254:
        raise ValueError(f"ID инструмента на шине — 0..254, получено {sender_id}")
    if vesc_id == sender_id:
        raise ValueError("ID инструмента совпадает с ID опрашиваемого VESC")
    can_id = make_can_id(CAN_PACKET_PROCESS_SHORT_BUFFER, vesc_id)
    assert (can_id >> 8) in SENT_PACKETS
    return can_id, bytes([sender_id, PROCESS_AND_REPLY, COMM_GET_APPCONF])


def crc16(data: bytes) -> int:
    """CRC16 VESC (crc.c): CCITT, многочлен 0x1021, начальное значение 0."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def float32_auto(raw: int) -> float:
    """buffer_get_float32_auto из прошивки VESC: свой формат знак/порядок/мантисса без потерь для float."""
    exponent = (raw >> 23) & 0xFF
    mantissa = raw & 0x7FFFFF
    negative = bool(raw & (1 << 31))
    significand = 0.0
    if exponent != 0 or mantissa != 0:
        significand = mantissa / (8388608.0 * 2.0) + 0.5
        exponent -= 126
    value = significand * (2.0 ** exponent)
    return -value if negative else value


@dataclass
class Reply:
    """Ответ одного VESC на запрос буфера."""

    controller_id: int
    payload: bytes


@dataclass
class Reassembler:
    """Сборка ответа, адресованного sender_id, из кадров FILL_RX_BUFFER(_LONG) и PROCESS_RX_BUFFER.

    Кадры FILL не несут ID отправителя, поэтому опрашивать VESC нужно по одному.
    """

    sender_id: int
    buffer: bytearray = field(default_factory=lambda: bytearray(4096))
    errors: List[str] = field(default_factory=list)

    def feed(self, can_id: int, data: bytes) -> Optional[Reply]:
        can_id &= CAN_EFF_MASK
        packet_id, destination = can_id >> 8, can_id & 0xFF
        if destination != self.sender_id:
            return None
        if packet_id == CAN_PACKET_FILL_RX_BUFFER and len(data) >= 2:
            offset = data[0]
            self.buffer[offset:offset + len(data) - 1] = data[1:]
        elif packet_id == CAN_PACKET_FILL_RX_BUFFER_LONG and len(data) >= 3:
            offset = (data[0] << 8) | data[1]
            self.buffer[offset:offset + len(data) - 2] = data[2:]
        elif packet_id == CAN_PACKET_PROCESS_RX_BUFFER and len(data) >= 6:
            length = (data[2] << 8) | data[3]
            expected_crc = (data[4] << 8) | data[5]
            payload = bytes(self.buffer[:length])
            if crc16(payload) != expected_crc:
                self.errors.append(f"VESC {data[0]}: CRC ответа не сошёлся ({crc16(payload):#06x} != {expected_crc:#06x})")
                return None
            return Reply(controller_id=data[0], payload=payload)
        elif packet_id == CAN_PACKET_PROCESS_SHORT_BUFFER and len(data) >= 2:
            return Reply(controller_id=data[0], payload=bytes(data[2:]))
        return None


def parse_appconf_head(payload: bytes) -> dict:
    """Первые поля ответа COMM_GET_APPCONF: команда, подпись, controller_id, timeout_msec, timeout_brake_current."""
    if len(payload) < 14 or payload[0] != COMM_GET_APPCONF:
        raise ValueError(f"не ответ COMM_GET_APPCONF: {payload[:4].hex()} ({len(payload)} байт)")
    signature, controller_id, timeout_msec, brake_raw = struct.unpack(">IBII", payload[1:14])
    return {
        "signature": f"{signature:#010x}",
        "controller_id": controller_id,
        "timeout_msec": timeout_msec,
        "timeout_brake_current": round(float32_auto(brake_raw), 3),
    }


def open_socket(interface: str, sender_id: int) -> socket.socket:
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    # Только расширенные кадры, адресованные инструменту: чужой трафик шины (STATUS 50 Гц) не будит recv.
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                    struct.pack("=II", CAN_EFF_FLAG | sender_id, CAN_EFF_FLAG | 0xFF))
    sock.bind((interface,))
    return sock


def query(sock, vesc_id: int, sender_id: int, timeout_s: float) -> dict:
    can_id, data = request_frame(vesc_id, sender_id)
    sock.send(CAN_FRAME.pack(can_id | CAN_EFF_FLAG, len(data), data.ljust(8, b"\x00")))
    assembler = Reassembler(sender_id)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        sock.settimeout(max(0.01, deadline - time.monotonic()))
        try:
            raw = sock.recv(CAN_FRAME.size)
        except socket.timeout:
            break
        frame_id, length, frame_data = CAN_FRAME.unpack(raw)
        reply = assembler.feed(frame_id, frame_data[:length])
        if reply is None:
            continue
        result = {"id": vesc_id, **parse_appconf_head(reply.payload)}
        if reply.controller_id != vesc_id or result["controller_id"] != vesc_id:
            result["warning"] = f"ответил VESC {reply.controller_id}, в настройках controller_id {result['controller_id']}"
        return result
    return {"id": vesc_id, "error": "нет ответа за %.1f с" % timeout_s, "details": assembler.errors}


def main(argv: Optional[Iterable[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--iface", default="can0")
    parser.add_argument("--ids", type=int, nargs="+", required=True, help="ID VESC на шине (робот: 49 94 81 124)")
    parser.add_argument("--sender", type=int, default=DEFAULT_SENDER_ID, help="ID инструмента на шине")
    parser.add_argument("--timeout", type=float, default=1.0, help="ожидание ответа одного VESC, с")
    parser.add_argument("--dry-run", action="store_true", help="напечатать кадры запроса и выйти")
    args = parser.parse_args(list(argv) if argv is not None else None)
    if args.dry_run:
        for vesc_id in args.ids:
            can_id, data = request_frame(vesc_id, args.sender)
            print(json.dumps({"id": vesc_id, "can_id": f"{can_id:#x}", "data": data.hex()}))
        return 0
    failed = 0
    with open_socket(args.iface, args.sender) as sock:
        for vesc_id in args.ids:
            result = query(sock, vesc_id, args.sender, args.timeout)
            failed += "error" in result
            print(json.dumps(result, ensure_ascii=False), flush=True)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
