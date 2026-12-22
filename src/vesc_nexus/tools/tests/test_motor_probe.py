"""Тесты motor_probe: разбор датчиков и хода, что уходит в шину, чем кончается проба. Без железа: сокеты подменены.

Углы переходов — с робота 21.12.2026 (krikz/rob_box_project#6750): VESC 124 — датчики ровные; дребезг одного фронта —
как у VESC 49 (в разных прогонах там был один и тот же фронт).
"""
import json
import socket
import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import motor_probe as tool  # noqa: E402
import read_app_timeout as can_tool  # noqa: E402
import vesc_can  # noqa: E402

SENDER = 253
WHEEL_124 = [(0, 6), (32, 4), (92, 5), (150, 1), (205, 3), (267, 2), (332, 6), (392, 4), (450, 5), (509, 1), (565, 3),
             (627, 2), (690, 6)]
#: Фронт 6→2 на 27° с отскоком: первые семь переходов прошивки попадают на него трижды.
BOUNCING_EDGE = [(0, 6), (27, 2), (28, 6), (29, 2), (92, 3), (152, 1), (209, 5), (271, 4), (328, 6), (388, 2), (452, 3),
                 (514, 1), (571, 5), (632, 4), (689, 6)]


def hall_points(changes, length=720):
    """Точки графика hall_analyze: состояние датчиков в каждом градусе."""
    points = []
    state = None
    starts = dict(changes)
    for angle in range(length):
        state = starts.get(angle, state)
        points.append((float(angle), state))
    return points


# ─── Разбор ─────────────────────────────────────────────────────────────────

def test_even_hall_sensors_are_reported_healthy():
    result = tool.analyze_hall(hall_points(WHEEL_124))
    assert result["sectors_deg"] == [60, 58, 55, 62, 65, 60, 58, 59, 56, 62, 63]
    assert result["max_deviation_deg"] == 5 and result["bounces"] == [] and result["verdict"] == "датчики в норме"


def test_a_bouncing_edge_is_not_taken_for_misaligned_sensors():
    result = tool.analyze_hall(hall_points(BOUNCING_EDGE))
    assert result["bounces"] == [{"angle": 27.0, "edge": "6→2"}]
    assert result["sectors_deg"][0] == 63 and result["max_deviation_deg"] <= 5  # а прошивка видит сектора по 1°
    assert result["verdict"].startswith("дребезг")


@pytest.mark.parametrize("changes,length,verdict", [
    (WHEEL_124, 600, "точек мало"),
    ([(0, 7)], 720, "все линии датчиков в одном уровне"),
    ([(0, 6), (60, 4), (180, 1), (240, 3), (300, 2), (360, 6), (420, 4), (540, 1), (600, 3), (660, 2)], 720,
     "состояний меньше шести"),
    ([(0, 6), (40, 4), (100, 5), (160, 1), (235, 3), (280, 2), (340, 6), (400, 4), (460, 5), (520, 1), (595, 3),
      (640, 2), (700, 6)], 720, "сектор отличается от 60°"),
])
def test_hall_verdicts(changes, length, verdict):
    assert tool.analyze_hall(hall_points(changes, length))["verdict"].startswith(verdict)


def run_statuses(speed_at, seconds=5.0, current=0.3):
    return [vesc_can.VescStatus(vesc_id=124, erpm=speed_at(index / 50.0), rpm=0.0, current=current, duty=0.03,
                                timestamp=100.0 + index / 50.0) for index in range(int(seconds * 50))]


def run_tachometer(speed_at, seconds=20.0):
    """Тахометр ротора со скоростью speed_at(время), эл. об/мин: 6 шагов на оборот, 5 отсчётов в секунду."""
    turns = 0.0
    readings = []
    for index in range(int(seconds * 50)):
        if index % 10 == 0:
            readings.append((100.0 + index / 50.0, int(turns * 6)))
        turns += speed_at(index / 50.0) / 60.0 / 50.0
    return readings


def speed_with_dips(moment):
    """Как VESC 49 22.12.2026: 200 eRPM, и раз в оборот ротора (10 эл. оборотов, 3 с) — провал на 0,12 с до 20."""
    return 20.0 if 1.0 <= moment % 3.0 < 1.12 else 200.0


def test_a_dip_of_the_estimate_is_not_a_stopped_wheel():
    result = tool.analyze_run(run_statuses(speed_with_dips, seconds=20.0), 0.7, run_tachometer(lambda moment: 200.0))
    assert result["dips"] == 7 and result["deepest_dip"] == 0.1 and result["erpm_median"] == 200.0
    assert result["verdict"].startswith("ошибается оценка скорости")
    assert result["tachometer_turns"] - result["erpm_turns"] == pytest.approx(result["turns_missing_in_dips"], abs=0.4)
    assert result["electrical_turns_between_dips"] == [pytest.approx(10.0, abs=0.2)] * 6
    assert result["rotor_places"] == [{"pole_pair": pytest.approx(3.4, abs=0.2), "dips": 7}]


def test_a_wheel_that_does_slow_down_is_told_by_the_tachometer():
    statuses = run_statuses(speed_with_dips, seconds=20.0)
    result = tool.analyze_run(statuses, 0.7, run_tachometer(speed_with_dips))
    assert result["dips"] == 7 and result["verdict"].startswith("колесо и правда замедляется")


@pytest.mark.parametrize("seconds,tachometer,verdict", [
    (20.0, [], "STATUS_5"),
    (5.0, run_tachometer(lambda moment: 200.0, 5.0), "повторить дольше"),
])
def test_dips_are_not_judged_without_evidence(seconds, tachometer, verdict):
    result = tool.analyze_run(run_statuses(speed_with_dips, seconds=seconds), 0.7, tachometer)
    assert result["dips"] >= 1 and verdict in result["verdict"]


def test_a_place_on_the_seam_of_the_rotor_turn_is_one_place():
    assert tool.rotor_places([9.9, 25.0, 10.05, 0.1, 19.95], 10) == [{"pole_pair": 0.0, "dips": 4},
                                                                     {"pole_pair": 5.0, "dips": 1}]


def test_steady_run_has_no_dips_and_the_start_is_not_counted():
    result = tool.analyze_run(run_statuses(lambda moment: -217.0 if moment > 0.5 else 0.0), settle_s=0.7)
    assert result["dips"] == 0 and result["erpm_median"] == 217.0 and result["current_mean_a"] == 0.3
    assert result["verdict"] == "провалов нет" and "error" not in result


def test_a_wheel_that_does_not_turn_is_an_error():
    assert tool.analyze_run(run_statuses(lambda moment: 5.0), settle_s=0.7)["error"] == "колесо стоит"
    assert "мало" in tool.analyze_run(run_statuses(lambda moment: 200.0, seconds=0.9), settle_s=0.7)["error"]


def test_motor_rl_reply():
    payload = bytes([tool.COMM_DETECT_MOTOR_R_L]) + struct.pack(">iii", 212_500, 296_400, 31_000)
    assert tool.parse_motor_rl(payload) == {"r_mohm": 212.5, "l_uh": 296.4, "ld_lq_diff_uh": 31.0}
    with pytest.raises(ValueError, match="замер не удался"):
        tool.parse_motor_rl(bytes([tool.COMM_DETECT_MOTOR_R_L]) + bytes(12))
    with pytest.raises(ValueError, match="не ответ"):
        tool.parse_motor_rl(b"\x04\x00")


def test_hall_table_reply():
    table = [255, 167, 100, 133, 33, 0, 67, 255]
    assert tool.parse_hall_table(bytes([tool.COMM_DETECT_HALL_FOC] + table + [0])) == {"hall_table": table}
    with pytest.raises(ValueError, match="не удалось"):
        tool.parse_hall_table(bytes([tool.COMM_DETECT_HALL_FOC] + table + [1]))


# ─── Что уходит в шину ──────────────────────────────────────────────────────

@pytest.mark.parametrize("payload,packet", [
    (bytes([tool.COMM_TERMINAL_CMD]) + b"volt", can_tool.CAN_PACKET_PROCESS_SHORT_BUFFER),
    (bytes([tool.COMM_TERMINAL_CMD]) + b"hall_analyze 10", can_tool.CAN_PACKET_PROCESS_RX_BUFFER),
])
def test_request_reaches_the_vesc_whole(payload, packet):
    frames = tool.request_frames(49, SENDER, payload)
    assert frames[-1][0] >> 8 == packet and all(can_id & 0xFF == 49 and len(data) <= 8 for can_id, data in frames)
    vesc = can_tool.Reassembler(sender_id=49)  # у приёмника VESC те же форматы
    reply = [vesc.feed(can_id, data) for can_id, data in frames][-1]
    assert reply.payload == payload and reply.controller_id == SENDER


@pytest.mark.parametrize("command", [13, 16, 5, 6, 8])  # запись mcconf и appconf, команды мотору
def test_only_known_commands_are_sent(command):
    with pytest.raises(ValueError, match="не отправляет"):
        tool.request_frames(49, SENDER, bytes([command]))


def test_duty_is_limited():
    assert tool.duty_frame(49, 0.03) == (49, struct.pack(">i", 3000))
    with pytest.raises(ValueError):
        tool.duty_frame(49, 0.21)


def test_watch_hears_only_its_vesc():
    filters = list(struct.iter_unpack("=II", tool.watch_filters(49)))
    assert all(mask & 0x20000000 == 0 for _, mask in filters)  # с битом ошибок в маске сокет слышит только их

    def heard(packet, vesc_id):
        can_id = can_tool.CAN_EFF_FLAG | can_tool.make_can_id(packet, vesc_id)
        return any(can_id & mask == wanted & mask for wanted, mask in filters)

    watched = (vesc_can.CAN_PACKET_STATUS, vesc_can.CAN_PACKET_STATUS_5) + tool.MOTOR_COMMAND_PACKETS
    assert all(heard(packet, 49) and not heard(packet, 94) for packet in watched)
    assert not heard(16, 49)  # STATUS_4: температуры пробе не нужны


# ─── Пробы на подменённой шине ──────────────────────────────────────────────

class Clock:
    """Время пробы: сон и ожидание кадра двигают его сами, тест не ждёт."""

    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    time = monotonic

    def sleep(self, seconds):
        self.now += seconds


class FakeSocket:
    """Сокет CAN: кадры — от source() по одному (None — тишина), отправленные разобраны в sent."""

    def __init__(self, clock, source=lambda: None):
        self.clock = clock
        self.source = source
        self.sent = []
        self.wait = 0.0

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def settimeout(self, seconds):
        self.wait = seconds

    def recv(self, size):
        frame = self.source()
        if frame is None:
            self.clock.sleep(self.wait)
            raise socket.timeout
        self.clock.sleep(0.001)
        can_id, data = frame
        return can_tool.CAN_FRAME.pack(can_id | can_tool.CAN_EFF_FLAG, len(data), data.ljust(8, b"\x00"))

    def send(self, packed):
        can_id, length, data = can_tool.CAN_FRAME.unpack(packed)
        self.sent.append((can_id & can_tool.CAN_EFF_MASK, data[:length]))


def status_frame(erpm, vesc_id=49):
    return can_tool.make_can_id(vesc_can.CAN_PACKET_STATUS, vesc_id), struct.pack(">ihh", erpm, 3, 30)


def tachometer_frame(steps, vesc_id=49):
    return can_tool.make_can_id(vesc_can.CAN_PACKET_STATUS_5, vesc_id), struct.pack(">ihh", steps, 294, 0)


def reply_frames(payload, vesc_id=49):
    """Ответ VESC инструменту теми же кадрами, что у прошивки."""
    if len(payload) <= 6:
        return [(can_tool.make_can_id(can_tool.CAN_PACKET_PROCESS_SHORT_BUFFER, SENDER), bytes([vesc_id, 0]) + payload)]
    return tool.set_mcconf.long_buffer_frames(SENDER, vesc_id, payload)


def float32_auto(value):
    """buffer_append_float32_auto прошивки: для обычных чисел совпадает с float32 IEEE 754."""
    return struct.pack(">f", value)


def hall_replies(points, ending=(b"Found 6 different states.", b"Maximum deviation: 5.00 degrees.", b"Done. Go to")):
    payloads = [bytes([tool.COMM_PRINT]) + b"Starting hall sensor analysis...\n"]
    for angle, state in points:
        for graph in range(4):  # графики 0..2 — линии датчиков, 3 — общее состояние
            shown = state if graph == tool.HALL_GRAPH else (state >> graph) & 1
            payloads.append(bytes([tool.COMM_PLOT_SET_GRAPH, graph]))
            payloads.append(bytes([tool.COMM_PLOT_DATA]) + float32_auto(angle) + float32_auto(shown))
    payloads += [bytes([tool.COMM_PRINT]) + line for line in ending]
    return iter([frame for payload in payloads for frame in reply_frames(payload)])


@pytest.fixture
def clock(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(tool, "time", clock)
    monkeypatch.setattr(tool.set_mcconf, "time", clock)
    return clock


@pytest.mark.parametrize("frame,reason", [
    (status_frame(0), None),
    ((can_tool.make_can_id(vesc_can.CAN_PACKET_SET_RPM, 49), bytes(4)), "ведёт другая программа"),  # и нулевая
    (None, "не шлёт STATUS"),
    (status_frame(-900), "крутится"),
    ((can_tool.make_can_id(vesc_can.CAN_PACKET_SET_RPM, 49), struct.pack(">i", 1500)), "ведёт другая программа"),
])
def test_probe_starts_only_on_a_free_standing_wheel(clock, frame, reason):
    result = tool.refusal(FakeSocket(clock, lambda: frame), 49)
    assert result is None if reason is None else reason in result


def test_duty_probe_ends_with_zeros(clock):
    sock = FakeSocket(clock)
    frames = (frame for steps in range(1000) for frame in (status_frame(200), tachometer_frame(steps), None))
    watch = FakeSocket(clock, lambda: next(frames))
    result, statuses, tachometer = tool.probe_duty(sock, watch, 49, 0.03, 5.0, 0.7, 10)
    assert result["dips"] == 0 and result["erpm_median"] == 200 and len(statuses) > 200
    assert [steps for _, steps in tachometer] == list(range(len(statuses)))
    assert {can_id for can_id, _ in sock.sent} == {49}  # только CAN_PACKET_SET_DUTY этому VESC
    assert {data for _, data in sock.sent[:-tool.STOP_FRAMES]} == {struct.pack(">i", 3000)}
    assert [data for _, data in sock.sent[-tool.STOP_FRAMES:]] == [bytes(4)] * tool.STOP_FRAMES


def test_duty_probe_yields_to_another_program(clock):
    sock = FakeSocket(clock)
    own = tool.duty_frame(49, 0.03)  # свои кадры сокет слышит тоже: SocketCAN отдаёт их всем на плате
    frames = iter([own, status_frame(200), None] * 10 + [(own[0], bytes(4))])
    with pytest.raises(ValueError, match="другая программа"):
        tool.probe_duty(sock, FakeSocket(clock, lambda: next(frames)), 49, 0.03, 5.0, 0.7, 10)
    assert [data for _, data in sock.sent[-tool.STOP_FRAMES:]] == [bytes(4)] * tool.STOP_FRAMES


def test_interrupted_duty_probe_still_ends_with_zeros(clock):
    sock = FakeSocket(clock)

    def interrupt():
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        tool.probe_duty(sock, FakeSocket(clock, interrupt), 49, 0.03, 5.0, 0.7, 10)
    assert [data for _, data in sock.sent] == [struct.pack(">i", 3000)] + [bytes(4)] * tool.STOP_FRAMES


def test_hall_probe_reads_the_combined_graph(clock):
    frames = hall_replies(hall_points(WHEEL_124))
    result, points = tool.probe_hall(FakeSocket(clock, lambda: next(frames, None)), 49, SENDER, 10.0)
    assert len(points) == 720 and points[40] == (40.0, 4)
    assert result["verdict"] == "датчики в норме"
    assert result["firmware"] == ["Found 6 different states.", "Maximum deviation: 5.00 degrees."]


@pytest.mark.parametrize("points,ending,message", [
    (hall_points(WHEEL_124, 90), [b"Fault occured while analyzing hall sensors: FAULT_CODE_DRV"], "FAULT_CODE_DRV"),
    ([], [b"Invalid argument(s). Current must be between 0.0 and 9.00"], "must be between"),
])
def test_hall_probe_that_the_vesc_did_not_finish_is_an_error(clock, points, ending, message):
    frames = hall_replies(points, ending)
    with pytest.raises(ValueError, match=message):
        tool.probe_hall(FakeSocket(clock, lambda: next(frames, None)), 49, SENDER, 10.0)


def test_terminal_prints_the_answer_and_refuses_other_commands(clock):
    frames = iter(reply_frames(bytes([tool.COMM_PRINT]) + b"No faults registered since startup\n"))
    sock = FakeSocket(clock, lambda: next(frames, None))
    assert tool.probe_terminal(sock, 49, SENDER, "faults")["lines"] == ["No faults registered since startup"]
    with pytest.raises(ValueError, match="не из списка"):
        tool.probe_terminal(sock, 49, SENDER, "foc_encoder_detect 5")


# ─── Командная строка ───────────────────────────────────────────────────────

@pytest.mark.parametrize("arguments,message", [
    (["hall"], "--wheels-up"),
    (["hall-table"], "--wheels-up"),
    (["rl"], "--wheels-up"),
    (["duty"], "--wheels-up"),
    (["hall", "--wheels-up", "--current", "40"], "--current"),
    (["hall", "--wheels-up", "--runs", "0"], "--runs"),
    (["duty", "--wheels-up", "--duty", "0"], "--duty"),
    (["duty", "--wheels-up", "--duty", "0.5"], "--duty"),
    (["duty", "--wheels-up", "--seconds", "0.5"], "--seconds"),
    (["duty", "--wheels-up", "--pole-pairs", "0"], "--pole-pairs"),
])
def test_unsafe_arguments_are_refused_before_the_bus_is_opened(monkeypatch, capsys, arguments, message):
    monkeypatch.setattr(tool.can_tool, "open_socket", lambda *unused: pytest.fail("шина открыта"))
    with pytest.raises(SystemExit) as stop:
        tool.main(arguments[:1] + ["--ids", "49"] + arguments[1:])
    assert stop.value.code == 2 and message in capsys.readouterr().err


@pytest.fixture
def bus(clock, monkeypatch):
    """Шина, на которой VESC 49 стоит и отвечает на duty, а VESC 94 молчит."""
    opened = []

    def open_socket(iface, sender):
        opened.append(FakeSocket(clock))
        return opened[-1]

    def open_watch(iface, vesc_id):
        def source():
            clock.sleep(0.015)
            leading = any(data != bytes(4) for _, data in opened[-1].sent[-1:])
            return status_frame(200 if leading else 0) if vesc_id == 49 else None

        return FakeSocket(clock, source)

    monkeypatch.setattr(tool.can_tool, "open_socket", open_socket)
    monkeypatch.setattr(tool, "open_watch", open_watch)
    return opened


def test_every_wheel_gets_a_line_and_a_silent_one_no_current(bus, capsys, tmp_path):
    save = tmp_path / "probe.jsonl"
    assert tool.main(["duty", "--ids", "49", "94", "--wheels-up", "--seconds", "3", "--save", str(save)]) == 1
    healthy, silent = [json.loads(line) for line in capsys.readouterr().out.splitlines()]
    assert healthy["id"] == 49 and healthy["dips"] == 0 and "error" not in healthy
    assert silent["id"] == 94 and "не шлёт STATUS" in silent["error"]
    assert bus[1].sent == []
    saved = [json.loads(line) for line in save.read_text(encoding="utf-8").splitlines()]
    assert len(saved[0]["statuses"]) > 100 and saved[0]["tachometer"] == [] and saved[1]["error"] == silent["error"]


def test_interrupt_is_reported_with_its_own_exit_code(bus, monkeypatch, capsys):
    def interrupt(*unused):
        raise KeyboardInterrupt

    monkeypatch.setattr(tool, "probe_motor", interrupt)
    assert tool.main(["rl", "--ids", "49", "--wheels-up"]) == 130
    assert "прервано" in capsys.readouterr().err
