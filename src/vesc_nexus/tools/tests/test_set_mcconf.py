"""Тесты set_mcconf: план изменения, кадры длинного буфера как у прошивки, сухой прогон и запись с проверкой.

Шина подменена: чтение конфига и сокет — заглушки, VESC «применяет» записанный буфер. Схема полей — отрывок в стиле
confgenerator.c из test_read_mcconf.
"""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import read_app_timeout as can_tool  # noqa: E402
import read_mcconf as mc  # noqa: E402
import set_mcconf as tool  # noqa: E402
from test_read_mcconf import HEADER, SNIPPET, config_bytes  # noqa: E402

SIGNATURE = 1065524471


@pytest.fixture
def specs():
    return mc.parse_serializer(SNIPPET)


def test_long_buffer_frames_reassemble_like_the_firmware():
    payload = bytes([tool.COMM_SET_MCCONF]) + bytes(range(256)) * 2  # 513 байт: и FILL, и FILL_LONG
    frames = tool.long_buffer_frames(49, 253, payload)
    assert all(can_id & 0xFF == 49 for can_id, _ in frames)
    kinds = [can_id >> 8 for can_id, _ in frames]
    assert kinds[0] == can_tool.CAN_PACKET_FILL_RX_BUFFER and kinds[-1] == can_tool.CAN_PACKET_PROCESS_RX_BUFFER
    assert can_tool.CAN_PACKET_FILL_RX_BUFFER_LONG in kinds
    assert all(len(data) <= 8 for _, data in frames)
    assembler = can_tool.Reassembler(sender_id=49)  # приёмник VESC: те же форматы FILL / PROCESS
    replies = [assembler.feed(can_id | can_tool.CAN_EFF_FLAG, data) for can_id, data in frames]
    assert replies[-1] is not None and replies[-1].payload == payload and replies[-1].controller_id == 253
    assert frames[-1][1][1] == 0  # commands_send 0: выполнить и ответить отправителю


def test_plan_changes_only_the_bytes_of_the_field(specs):
    config = config_bytes()
    after, changes, changed = tool.plan_change(config, specs, SIGNATURE, {"foc_hall_interp_erpm": 50.0},
                                               {"foc_hall_interp_erpm": 150.0})
    assert changes == {"foc_hall_interp_erpm": (150.0, 50.0)}
    assert 0 < len(changed) <= 4 and all(index >= len(config) - 4 for index in changed)
    assert mc.decode(after, specs)["foc_hall_interp_erpm"].value == 50.0


@pytest.mark.parametrize("new,expect,message", [
    ({"foc_hall_interp_erpm": 50.0}, {"foc_hall_interp_erpm": 120.0}, "ждали"),
    ({"foc_magic": 1.0}, {}, "нет в mc_configuration"),
    ({"foc_hall_interp_erpm": 50.0}, {"foc_magic": 1.0}, "нет в mc_configuration"),
])
def test_plan_refuses_surprises(specs, new, expect, message):
    with pytest.raises(ValueError, match=message):
        tool.plan_change(config_bytes(), specs, SIGNATURE, new, expect)


def test_plan_refuses_a_foreign_signature(specs):
    with pytest.raises(ValueError, match="подпись"):
        tool.plan_change(config_bytes(signature=7), specs, SIGNATURE, {"foc_hall_interp_erpm": 50.0}, {})


def test_assignments():
    assert tool.parse_assignments(["a=1", "b = -2.5"]) == {"a": 1.0, "b": -2.5}
    with pytest.raises(ValueError):
        tool.parse_assignments(["a"])


class FakeVesc:
    """VESC на подменённой шине: отдаёт конфиг, «применяет» записанный буфер."""

    def __init__(self, config):
        self.config = config
        self.writes = []

    def read(self, sock, vesc_id, sender_id, attempts=4):
        return self.config

    def send(self, sock, frames):
        frames = list(frames)
        assembler = can_tool.Reassembler(sender_id=frames[0][0] & 0xFF)
        payload = [assembler.feed(can_id | can_tool.CAN_EFF_FLAG, data) for can_id, data in frames][-1].payload
        assert payload[0] == tool.COMM_SET_MCCONF
        self.writes.append(payload[1:])
        self.config = payload[1:]


@pytest.fixture
def bench(tmp_path, monkeypatch):
    (tmp_path / "confgenerator.c").write_text(SNIPPET, encoding="utf-8")
    (tmp_path / "confgenerator.h").write_text(HEADER, encoding="utf-8")
    vesc = FakeVesc(config_bytes())

    class NullSocket:
        def __enter__(self):
            return self

        def __exit__(self, *exc):
            return False

    monkeypatch.setattr(tool.can_tool, "open_socket", lambda iface, sender: NullSocket())
    monkeypatch.setattr(tool, "read_config", vesc.read)
    monkeypatch.setattr(tool, "send_frames", vesc.send)
    monkeypatch.setattr(tool, "wait_reply", lambda sock, sender, command, timeout: bytes([command]))
    monkeypatch.setattr(tool.time, "sleep", lambda seconds: None)
    base = ["--ids", "49", "--confgenerator", str(tmp_path / "confgenerator.c"),
            "--header", str(tmp_path / "confgenerator.h"), "--backup", str(tmp_path / "backup.jsonl")]
    return vesc, base, tmp_path


def _lines(capsys):
    return [json.loads(line) for line in capsys.readouterr().out.splitlines()]


def test_dry_run_sends_nothing_but_keeps_a_backup(bench, capsys):
    vesc, base, tmp_path = bench
    assert tool.main(base + ["--set", "foc_hall_interp_erpm=50", "--expect", "foc_hall_interp_erpm=150"]) == 0
    assert vesc.writes == []
    (line,) = _lines(capsys)
    assert line["dry_run"] is True and line["changes"] == {"foc_hall_interp_erpm": [150.0, 50.0]}
    assert json.loads((tmp_path / "backup.jsonl").read_text(encoding="utf-8"))["mcconf_hex"] == config_bytes().hex()


def test_confirm_writes_and_checks_the_readback(bench, capsys):
    vesc, base, _ = bench
    assert tool.main(base + ["--set", "foc_hall_interp_erpm=50", "--expect", "foc_hall_interp_erpm=150", "--confirm"]) == 0
    assert len(vesc.writes) == 1
    (line,) = _lines(capsys)
    assert line["ack"] is True and line["differs_from_written"] == [] and "error" not in line


def test_wrong_current_value_writes_nothing(bench, capsys):
    vesc, base, _ = bench
    assert tool.main(base + ["--set", "foc_hall_interp_erpm=50", "--expect", "foc_hall_interp_erpm=500", "--confirm"]) == 1
    assert vesc.writes == []
    assert "ждали 500" in _lines(capsys)[0]["error"]


def test_restore_writes_back_the_first_backup(bench, capsys):
    vesc, base, tmp_path = bench
    tool.main(base + ["--set", "foc_hall_interp_erpm=50", "--confirm"])  # копия 150 в backup.jsonl, в VESC 50
    capsys.readouterr()
    restore_args = [arg if arg != str(tmp_path / "backup.jsonl") else str(tmp_path / "backup2.jsonl") for arg in base]
    assert tool.main(restore_args + ["--restore", str(tmp_path / "backup.jsonl"), "--confirm"]) == 0
    assert vesc.config == config_bytes()
    assert _lines(capsys)[0]["changes"] == {"foc_hall_interp_erpm": [50.0, 150.0]}
