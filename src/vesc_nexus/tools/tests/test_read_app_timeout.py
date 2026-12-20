"""Тесты read_app_timeout: запрос настроек VESC и сборка ответа. Железо, сокет и python-can не нужны.

Кадры ответа строятся так же, как их режет прошивка (comm_can.c, comm_can_send_buffer): до 6 байт —
PROCESS_SHORT_BUFFER, длиннее — FILL_RX_BUFFER по 7 байт до смещения 255, дальше FILL_RX_BUFFER_LONG по 6 и в конце
PROCESS_RX_BUFFER с длиной и CRC16. Число float — как buffer_append_float32_auto.
"""
import math
import socket
import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import read_app_timeout as tool  # noqa: E402

SENDER = tool.DEFAULT_SENDER_ID


def float32_auto_raw(number: float) -> int:
    """buffer_append_float32_auto из прошивки VESC."""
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


def appconf_payload(controller_id: int, timeout_msec: int, brake_current: float, tail: int = 400) -> bytes:
    """Ответ COMM_GET_APPCONF: команда, подпись, первые поля app_configuration и остальное (здесь — нули)."""
    head = struct.pack(">BIBII", tool.COMM_GET_APPCONF, 0x2A5B3F71, controller_id, timeout_msec,
                       float32_auto_raw(brake_current))
    return head + bytes(tail)


def firmware_frames(payload: bytes, vesc_id: int, destination: int = SENDER):
    """comm_can_send_buffer(destination, payload, len, send=1) — список (can_id с EFF, данные)."""
    frames = []

    def frame(packet_id, data):
        frames.append((tool.CAN_EFF_FLAG | (packet_id << 8) | destination, bytes(data)))

    if len(payload) <= 6:
        frame(tool.CAN_PACKET_PROCESS_SHORT_BUFFER, [vesc_id, 1, *payload])
        return frames
    end_a = 0
    for offset in range(0, len(payload), 7):
        if offset > 255:
            break
        end_a = offset + 7
        frame(tool.CAN_PACKET_FILL_RX_BUFFER, [offset, *payload[offset:offset + 7]])
    for offset in range(end_a, len(payload), 6):
        frame(tool.CAN_PACKET_FILL_RX_BUFFER_LONG, [offset >> 8, offset & 0xFF, *payload[offset:offset + 6]])
    crc = tool.crc16(payload)
    frame(tool.CAN_PACKET_PROCESS_RX_BUFFER,
          [vesc_id, 1, len(payload) >> 8, len(payload) & 0xFF, crc >> 8, crc & 0xFF])
    return frames


class FakeSocket:
    """Сокет SocketCAN: запоминает отправленные кадры, отдаёт заготовленный ответ, потом — таймаут."""

    def __init__(self, replies):
        self.sent = []
        self.replies = list(replies)

    def send(self, raw):
        self.sent.append(tool.CAN_FRAME.unpack(raw))

    def settimeout(self, _seconds):
        pass

    def recv(self, _size):
        if not self.replies:
            raise socket.timeout()
        can_id, data = self.replies.pop(0)
        return tool.CAN_FRAME.pack(can_id, len(data), data.ljust(8, b"\x00"))


# ─── Запрос ─────────────────────────────────────────────────────────────────

def test_request_is_a_single_get_appconf_frame_and_never_a_motor_command():
    can_id, data = tool.request_frame(49, SENDER)
    assert can_id >> 8 == tool.CAN_PACKET_PROCESS_SHORT_BUFFER and can_id & 0xFF == 49
    assert data == bytes([SENDER, tool.PROCESS_AND_REPLY, tool.COMM_GET_APPCONF])
    assert tool.SENT_PACKETS == {tool.CAN_PACKET_PROCESS_SHORT_BUFFER}
    assert not tool.SENT_PACKETS & {0, 1, 2, 3, 4}  # duty, ток, торможение, RPM, позиция


@pytest.mark.parametrize("vesc_id,sender", [(253, 253), (255, 253), (49, 255)])
def test_request_rejects_bad_ids(vesc_id, sender):
    with pytest.raises(ValueError):
        tool.request_frame(vesc_id, sender)


# ─── Протокол ───────────────────────────────────────────────────────────────

def test_crc16_is_ccitt_xmodem():
    assert tool.crc16(b"123456789") == 0x31C3
    assert tool.crc16(b"") == 0


@pytest.mark.parametrize("value", [0.0, 2.5, -2.5, 30.0, 0.125, 1e-6, 123456.0])
def test_float32_auto_roundtrip(value):
    assert tool.float32_auto(float32_auto_raw(value)) == pytest.approx(value, rel=1e-6, abs=1e-12)


@pytest.mark.parametrize("length", [7, 255, 259, 260, 431])
def test_long_reply_is_reassembled_across_short_and_long_fill_frames(length):
    payload = bytes((i * 37) % 256 for i in range(length))
    assembler = tool.Reassembler(SENDER)
    replies = [assembler.feed(can_id, data) for can_id, data in firmware_frames(payload, 81)]
    assert all(reply is None for reply in replies[:-1])
    assert replies[-1] == tool.Reply(controller_id=81, payload=payload)


def test_short_reply_comes_as_one_frame():
    reply = tool.Reassembler(SENDER).feed(*firmware_frames(b"\x11\x01\x02", 94)[0])
    assert reply == tool.Reply(controller_id=94, payload=b"\x11\x01\x02")


def test_bad_crc_is_rejected_and_reported():
    frames = firmware_frames(appconf_payload(49, 1000, 0.0), 49)
    can_id, data = frames[-1]
    frames[-1] = (can_id, data[:5] + bytes([data[5] ^ 0xFF]))
    assembler = tool.Reassembler(SENDER)
    assert all(assembler.feed(*frame) is None for frame in frames)
    assert "CRC" in assembler.errors[0]


def test_frames_for_other_destinations_are_ignored():
    frames = firmware_frames(appconf_payload(49, 1000, 0.0), 49, destination=SENDER + 1)
    assert all(tool.Reassembler(SENDER).feed(*frame) is None for frame in frames)


def test_appconf_head_gives_the_timeout_and_brake_current():
    head = tool.parse_appconf_head(appconf_payload(124, 1000, 2.5))
    assert head == {"signature": "0x2a5b3f71", "controller_id": 124, "timeout_msec": 1000,
                    "timeout_brake_current": 2.5}
    with pytest.raises(ValueError):
        tool.parse_appconf_head(b"\x04" + bytes(20))  # другой ответ


# ─── Опрос ──────────────────────────────────────────────────────────────────

def test_query_sends_one_request_and_reads_the_timeout():
    sock = FakeSocket(firmware_frames(appconf_payload(49, 0, 0.0), 49))
    result = tool.query(sock, 49, SENDER, timeout_s=0.5)
    assert result == {"id": 49, "signature": "0x2a5b3f71", "controller_id": 49, "timeout_msec": 0,
                      "timeout_brake_current": 0.0}
    assert len(sock.sent) == 1
    can_id, length, data = sock.sent[0]
    assert can_id == tool.CAN_EFF_FLAG | (tool.CAN_PACKET_PROCESS_SHORT_BUFFER << 8) | 49
    assert data[:length] == bytes([SENDER, 0, tool.COMM_GET_APPCONF])


def test_query_flags_a_reply_from_another_controller_and_a_silent_vesc():
    sock = FakeSocket(firmware_frames(appconf_payload(81, 1000, 0.0), 81))
    assert "warning" in tool.query(sock, 49, SENDER, timeout_s=0.5)
    assert tool.query(FakeSocket([]), 94, SENDER, timeout_s=0.05)["error"].startswith("нет ответа")


def test_dry_run_prints_frames_without_a_socket(capsys):
    assert tool.main(["--dry-run", "--ids", "49", "94"]) == 0
    lines = capsys.readouterr().out.strip().splitlines()
    assert lines[0] == '{"id": 49, "can_id": "0x831", "data": "fd0011"}'
    assert len(lines) == 2
