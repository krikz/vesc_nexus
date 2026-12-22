#!/usr/bin/env python3
"""Пробы мотора силами самого VESC по CAN: датчики Холла, обмотки, ровность хода на малом duty. МОТОРЫ КРУТЯТСЯ.

Для колеса, которое идёт рывками, греется или тугое. Что чем искать:

* ``hall`` — команда ``hall_analyze`` прошивки: ротор ведут открытым контуром два электрических оборота по 1°, прошивка
  отдаёт состояние датчиков в каждой точке. Сектора инструмент считает сам: у исправных датчиков их шесть по ~60°.
  Вывод прошивки печатается рядом, но верить ему на дребезге нельзя: он берёт первые семь переходов и три перехода
  на одном фронте принимает за сдвиг датчиков («significantly misaligned»).
* ``duty`` — постоянный duty мимо регулятора: скорость, ток холостого хода и провалы скорости. Провал в STATUS ещё не
  остановка колеса: на малом ходу опоздавший фронт датчика сбивает оценку скорости прошивки 6.05, а ротор идёт ровно.
  Судит тахометр (STATUS_5): он считает шаги ротора и от этой оценки не зависит. По нему же — места провалов на роторе:
  каждое — магниты, на которых фронт датчика опаздывает.
* ``rl`` — сопротивление и индуктивность обмоток (``COMM_DETECT_MOTOR_R_L``): импульсы тока, ротор почти на месте.
* ``hall-table`` — таблица холлов FOC (``COMM_DETECT_HALL_FOC``): сравнить с той, что показывает ``read_mcconf.py``.
* ``terminal`` — команды терминала VESC, которые только читают: ``faults``, ``uptime``, ``hw_status``, ``foc_state``…

Настройки VESC не меняет ни одна проба: прошивка возвращает прежний конфиг сама, во флеш ничего не пишется.

Всё, что подаёт ток в мотор, требует ``--wheels-up``: колёса в воздухе, рядом никого. Перед пробой инструмент 0,6 с
слушает шину и не начинает, если VESC молчит, колесо крутится или кто-то шлёт ему команды, хотя бы нули. ``duty``
прекращается на первой чужой команде и кончается нулём, в том числе при Ctrl+C и обрыве ssh; ``hall`` и ``hall-table``
прошивка доводит до конца сама (~20 с) — остановить их можно только питанием.

Без python-can: сырой сокет SocketCAN, годится python3 самой платы. Рядом нужны ``read_app_timeout.py``,
``read_mcconf.py``, ``set_mcconf.py`` и ``vesc_can.py``::

    python3 motor_probe.py terminal --ids 49 94 81 124 --command faults
    python3 motor_probe.py hall --ids 49 --runs 3 --wheels-up
    python3 motor_probe.py duty --ids 124 94 --duty 0.03 --wheels-up

Печатает JSON по строке на пробу; код выхода 1, если хоть одна не вышла.
"""

from __future__ import annotations

import argparse
import json
import signal
import socket
import statistics
import struct
import sys
import time
from pathlib import Path
from typing import Iterable, Iterator, List, Optional, Sequence, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parent))

import read_app_timeout as can_tool  # noqa: E402
import set_mcconf  # noqa: E402  (длинный буфер и отправка кадров с паузами)
import vesc_can  # noqa: E402  (кодирование duty и разбор STATUS)

COMM_TERMINAL_CMD = 20
COMM_PRINT = 21
COMM_DETECT_MOTOR_R_L = 25
COMM_DETECT_HALL_FOC = 28
COMM_PLOT_DATA = 76
COMM_PLOT_SET_GRAPH = 78
#: Кроме этих запросов и CAN_PACKET_SET_DUTY инструмент не отправляет ничего.
SENT_COMMANDS = frozenset({COMM_TERMINAL_CMD, COMM_DETECT_MOTOR_R_L, COMM_DETECT_HALL_FOC})
READ_ONLY_TERMINAL = ("faults", "uptime", "hw_status", "foc_state", "fwinfo", "volt", "kv", "help")

#: Кадры, которыми VESC ведут другие программы: SET_DUTY, _CURRENT, _CURRENT_BRAKE, _RPM, _POS и относительные токи.
MOTOR_COMMAND_PACKETS = (0, 1, 2, 3, 4, 10, 11, 12, 13)
GUARD_LISTEN_S = 0.6
STANDSTILL_ERPM = 60.0

MAX_DUTY = 0.2
MAX_SECONDS = 30.0
MAX_CURRENT_A = 15.0
SEND_PERIOD_S = 0.02
STOP_FRAMES = 25

HALL_GRAPH = 3  # hall_analyze рисует четыре графика: три линии датчиков и общее состояние 1..6
HALL_POINTS = 720
SECTOR_DEG = 60.0
SECTOR_TOLERANCE_DEG = 10.0
#: Состояние, которое продержалось меньше и вернулось к прежнему, — дребезг фронта, а не сектор.
BOUNCE_DEG = 20.0

DIP_LOW = 0.5  # провал: скорость ниже половины медианы...
DIP_RECOVERED = 0.8  # ...и кончился, когда вернулась выше 0,8
MIN_STATUSES = 20
#: Меньше потерянного в провалах пути тахометр (шаг 1/6 эл. оборота, 5 раз в секунду) не рассудит.
MIN_LOST_TURNS = 0.8
SAME_PLACE_TURNS = 0.35  # провалы ближе — одно место ротора

ROTOR_POLE_PAIRS = 10  # мотор-колёса Rob Box: рисунок провалов повторяется каждые 10 эл. оборотов тахометра

Point = Tuple[float, int]


# ─── Разбор ─────────────────────────────────────────────────────────────────

def analyze_hall(points: Sequence[Point]) -> dict:
    """Сектора, дребезг и состояния датчиков по точкам (электрический угол, состояние 0..7) из hall_analyze."""
    edges: List[Tuple[float, int, int]] = []
    bounces: List[dict] = []
    for (_, before), (angle, after) in zip(points, points[1:]):
        if before == after:
            continue
        if edges and after == edges[-1][1] and angle - edges[-1][0] < BOUNCE_DEG:
            started, from_state, to_state = edges.pop()
            bounces.append({"angle": round(started % 360.0, 1), "edge": f"{from_state}→{to_state}"})
        else:
            edges.append((angle, before, after))
    sectors = [round(end[0] - start[0], 1) for start, end in zip(edges, edges[1:])]
    states = sorted({state for _, state in points})
    deviation = max((abs(sector - SECTOR_DEG) for sector in sectors), default=None)
    result = {"points": len(points), "states": states, "sectors_deg": sectors, "max_deviation_deg": deviation,
              "bounces": bounces}
    if len(points) < 0.9 * HALL_POINTS:
        result["verdict"] = "точек мало — потеряны кадры, повторить"
    elif 0 in states or 7 in states:
        result["verdict"] = "все линии датчиков в одном уровне — нет питания датчиков или обрыв"
    elif len(states) < 6:
        result["verdict"] = "состояний меньше шести — линия датчика не переключается"
    elif bounces:
        result["verdict"] = "дребезг фронта — разъём, провод датчиков или слабое поле части магнитов"
    elif deviation is None or deviation > SECTOR_TOLERANCE_DEG:
        result["verdict"] = f"сектор отличается от 60° больше чем на {SECTOR_TOLERANCE_DEG:.0f}°"
    else:
        result["verdict"] = "датчики в норме"
    return result


def find_dips(steady: Sequence[vesc_can.VescStatus], median: float) -> List[dict]:
    """Провалы скорости: момент дна, глубина, путь, недосчитанный против ровного хода (эл. обороты), и ток."""
    dips: List[dict] = []
    inside = False
    for before, item in zip(steady, steady[1:]):
        ratio = abs(item.erpm) / median
        if not inside and ratio < DIP_LOW:
            inside = True
            dips.append({"at": item.timestamp, "ratio": ratio, "lost_turns": 0.0, "currents": []})
        if inside:
            dip = dips[-1]
            if ratio < dip["ratio"]:
                dip.update(at=item.timestamp, ratio=ratio)
            missing = median - (abs(before.erpm) + abs(item.erpm)) / 2.0
            dip["lost_turns"] += missing * (item.timestamp - before.timestamp) / 60.0
            dip["currents"].append(abs(item.current))
            inside = ratio <= DIP_RECOVERED
    return dips


def turns_at(tachometer: Sequence[Point], moment: float) -> float:
    """Электрические обороты по тахометру в момент между двумя отсчётами."""
    for (start, first), (stop, last) in zip(tachometer, tachometer[1:]):
        if start <= moment <= stop:
            steps = first + (last - first) * (moment - start) / (stop - start)
            return steps / vesc_can.TACHOMETER_STEPS_PER_TURN
    raise ValueError("момент вне записи тахометра")


def rotor_places(turns: Iterable[float], pole_pairs: int) -> List[dict]:
    """Места провалов на роторе: пара полюсов, на которую они приходятся, и сколько их там."""
    groups: List[List[float]] = []
    for place in sorted(turn % pole_pairs for turn in turns):
        if groups and place - groups[-1][-1] < SAME_PLACE_TURNS:
            groups[-1].append(place)
        else:
            groups.append([place])
    if len(groups) > 1 and groups[0][0] + pole_pairs - groups[-1][-1] < SAME_PLACE_TURNS:  # место на стыке оборота
        groups[0] = [place - pole_pairs for place in groups.pop()] + groups[0]
    return [{"pole_pair": round(round(statistics.fmean(group), 1) % pole_pairs, 1), "dips": len(group)}
            for group in groups]


def judge_dips(steady: Sequence[vesc_can.VescStatus], dips: Sequence[dict], tachometer: Sequence[Point],
               pole_pairs: int) -> dict:
    """Стоит ли за провалами колесо: тахометр против интеграла скорости между первым и последним его отсчётом."""
    covered = [item for item in tachometer if steady[0].timestamp <= item[0] <= steady[-1].timestamp]
    if len(covered) < 2:
        return {"verdict": "провалы есть, но VESC не шлёт STATUS_5 — без тахометра не понять, замедлялось ли колесо"}
    start, stop = covered[0][0], covered[-1][0]
    dips = [dip for dip in dips if start <= dip["at"] <= stop]
    turns = abs(covered[-1][1] - covered[0][1]) / vesc_can.TACHOMETER_STEPS_PER_TURN
    by_erpm = sum((abs(before.erpm) + abs(item.erpm)) / 2.0 * (item.timestamp - before.timestamp) / 60.0
                  for before, item in zip(steady, steady[1:]) if start <= before.timestamp and item.timestamp <= stop)
    in_dips = sum(dip["lost_turns"] for dip in dips)
    dip_turns = [turns_at(covered, dip["at"]) for dip in dips]
    result = {
        "tachometer_turns": round(turns, 1),
        "erpm_turns": round(by_erpm, 1),
        "turns_missing_in_dips": round(in_dips, 1),
        "electrical_turns_between_dips": [round(abs(later - earlier), 1)
                                          for earlier, later in zip(dip_turns, dip_turns[1:])],
        "rotor_places": rotor_places(dip_turns, pole_pairs),
    }
    if in_dips < MIN_LOST_TURNS:
        result["verdict"] = "провалов мало, чтобы тахометр рассудил, — повторить дольше"
    elif turns - by_erpm >= in_dips / 2.0:
        result["verdict"] = "ошибается оценка скорости в VESC: по тахометру колесо шло ровно"
    else:
        result["verdict"] = "колесо и правда замедляется: тахометр сходится со скоростью"
    return result


def analyze_run(statuses: Sequence[vesc_can.VescStatus], settle_s: float, tachometer: Sequence[Point] = (),
                pole_pairs: int = ROTOR_POLE_PAIRS) -> dict:
    """Скорость, ток и провалы скорости за пробу постоянным duty; разгон settle_s не считается."""
    steady = [item for item in statuses if item.timestamp - statuses[0].timestamp >= settle_s]
    if len(steady) < MIN_STATUSES:
        return {"error": f"статусов после разгона {len(steady)} — мало для вывода"}
    speeds = [abs(item.erpm) for item in steady]
    median = statistics.median(speeds)
    currents = [abs(item.current) for item in steady]
    result = {"erpm_median": round(median, 1), "erpm_min": round(min(speeds), 1),
              "current_mean_a": round(statistics.fmean(currents), 2), "current_max_a": round(max(currents), 2)}
    if median < STANDSTILL_ERPM:
        return {**result, "error": "колесо стоит"}
    dips = find_dips(steady, median)
    result.update({"seconds": round(steady[-1].timestamp - steady[0].timestamp, 1), "dips": len(dips)})
    if not dips:
        return {**result, "verdict": "провалов нет"}
    result.update({
        "deepest_dip": round(min(dip["ratio"] for dip in dips), 2),
        "current_in_dips_a": round(statistics.fmean(amps for dip in dips for amps in dip["currents"]), 2),
    })
    return {**result, **judge_dips(steady, dips, tachometer, pole_pairs)}


def parse_motor_rl(payload: bytes) -> dict:
    """Ответ COMM_DETECT_MOTOR_R_L: сопротивление, индуктивность и разница Ld − Lq."""
    if len(payload) < 13 or payload[0] != COMM_DETECT_MOTOR_R_L:
        raise ValueError(f"не ответ COMM_DETECT_MOTOR_R_L: {payload[:4].hex()} ({len(payload)} байт)")
    resistance, inductance, difference = struct.unpack(">iii", payload[1:13])
    if resistance == 0 and inductance == 0:
        raise ValueError("прошивка вернула нули — замер не удался (ошибка VESC?)")
    return {"r_mohm": round(resistance / 1e3, 1), "l_uh": round(inductance / 1e3, 1),
            "ld_lq_diff_uh": round(difference / 1e3, 1)}


def parse_hall_table(payload: bytes) -> dict:
    """Ответ COMM_DETECT_HALL_FOC: углы восьми состояний (0..200 — это 0..360°, 255 — состояние не встретилось)."""
    if len(payload) < 10 or payload[0] != COMM_DETECT_HALL_FOC:
        raise ValueError(f"не ответ COMM_DETECT_HALL_FOC: {payload[:4].hex()} ({len(payload)} байт)")
    if payload[9] != 0:
        raise ValueError(f"определение не удалось, таблица {list(payload[1:9])}")
    return {"hall_table": list(payload[1:9])}


# ─── Шина ───────────────────────────────────────────────────────────────────

def request_frames(vesc_id: int, sender_id: int, payload: bytes) -> List[Tuple[int, bytes]]:
    """Запрос VESC кадрами CAN, как comm_can_send_buffer прошивки: до 6 байт — одним коротким кадром."""
    if payload[0] not in SENT_COMMANDS:
        raise ValueError(f"команду {payload[0]} этот инструмент не отправляет")
    if len(payload) <= 6:
        return [(can_tool.make_can_id(can_tool.CAN_PACKET_PROCESS_SHORT_BUFFER, vesc_id),
                 bytes([sender_id, can_tool.PROCESS_AND_REPLY]) + payload)]
    return set_mcconf.long_buffer_frames(vesc_id, sender_id, payload)


def duty_frame(vesc_id: int, duty: float) -> Tuple[int, bytes]:
    if abs(duty) > MAX_DUTY:
        raise ValueError(f"|duty| для пробы не больше {MAX_DUTY}")
    return can_tool.make_can_id(vesc_can.CAN_PACKET_SET_DUTY, vesc_id), vesc_can.encode_duty(duty)


def watch_filters(vesc_id: int) -> bytes:
    """Фильтры сокета наблюдения: STATUS и тахометр этого VESC и команды мотору, адресованные ему кем угодно."""
    mask = can_tool.CAN_EFF_FLAG | can_tool.CAN_EFF_MASK
    packets = (vesc_can.CAN_PACKET_STATUS, vesc_can.CAN_PACKET_STATUS_5) + MOTOR_COMMAND_PACKETS
    return b"".join(struct.pack("=II", can_tool.CAN_EFF_FLAG | can_tool.make_can_id(packet, vesc_id), mask)
                    for packet in packets)


def open_watch(iface: str, vesc_id: int) -> socket.socket:
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, watch_filters(vesc_id))
    sock.bind((iface,))
    return sock


def receive(sock, until: float) -> Iterator[Tuple[int, bytes]]:
    """Кадры (can_id без флага EFF, данные) до момента until по time.monotonic()."""
    while True:
        remaining = until - time.monotonic()
        if remaining <= 0:
            return
        sock.settimeout(remaining)
        try:
            raw = sock.recv(can_tool.CAN_FRAME.size)
        except socket.timeout:
            return
        can_id, length, data = can_tool.CAN_FRAME.unpack(raw)
        yield can_id & can_tool.CAN_EFF_MASK, data[:length]


def refusal(watch, vesc_id: int) -> Optional[str]:
    """Почему пробу начинать нельзя; None — можно."""
    last_status = None
    for can_id, data in receive(watch, time.monotonic() + GUARD_LISTEN_S):
        packet, _ = vesc_can.split_can_id(can_id)
        if packet in MOTOR_COMMAND_PACKETS:
            return f"VESC {vesc_id} уже ведёт другая программа: пакет {packet}, данные {data.hex()}"
        last_status = vesc_can.parse_status(can_id, data, pole_pairs=1) or last_status
    if last_status is None:
        return f"VESC {vesc_id} не шлёт STATUS"
    if abs(last_status.erpm) > STANDSTILL_ERPM:
        return f"колесо VESC {vesc_id} крутится: {last_status.erpm:.0f} eRPM"
    return None


def replies(sock, sender_id: int, quiet_s: float, limit_s: float) -> Iterator[bytes]:
    """Ответы VESC, пока он не замолчит на quiet_s или не выйдет limit_s."""
    assembler = can_tool.Reassembler(sender_id)
    limit = time.monotonic() + limit_s
    deadline = time.monotonic() + quiet_s
    while time.monotonic() < min(limit, deadline):
        for can_id, data in receive(sock, min(limit, deadline)):
            reply = assembler.feed(can_id, data)
            if reply is not None:
                deadline = time.monotonic() + quiet_s
                yield reply.payload
                break


def ask(sock, vesc_id: int, sender_id: int, payload: bytes, limit_s: float) -> bytes:
    """Один ответ с тем же кодом команды."""
    set_mcconf.send_frames(sock, request_frames(vesc_id, sender_id, payload))
    for reply in replies(sock, sender_id, limit_s, limit_s):
        if reply[:1] == payload[:1]:
            return reply
    raise ValueError(f"нет ответа за {limit_s:.0f} с")


# ─── Пробы ──────────────────────────────────────────────────────────────────

def probe_terminal(sock, vesc_id: int, sender_id: int, command: str) -> dict:
    if command not in READ_ONLY_TERMINAL:
        raise ValueError(f"команда «{command}» не из списка читающих: {', '.join(READ_ONLY_TERMINAL)}")
    set_mcconf.send_frames(sock, request_frames(vesc_id, sender_id, bytes([COMM_TERMINAL_CMD]) + command.encode()))
    lines = [reply[1:].decode("utf-8", "replace").strip() for reply in replies(sock, sender_id, 1.0, 5.0)
             if reply[0] == COMM_PRINT]
    if not lines:
        raise ValueError("нет ответа")
    return {"command": command, "lines": lines}


def probe_hall(sock, vesc_id: int, sender_id: int, current: float) -> Tuple[dict, List[Point]]:
    command = f"hall_analyze {current:g}"
    set_mcconf.send_frames(sock, request_frames(vesc_id, sender_id, bytes([COMM_TERMINAL_CMD]) + command.encode()))
    lines: List[str] = []
    points: List[Point] = []
    graph = 0
    for reply in replies(sock, sender_id, 4.0, 40.0):
        if reply[0] == COMM_PRINT:
            lines.append(reply[1:].decode("utf-8", "replace").strip())
            if lines[-1].startswith("Fault"):
                raise ValueError(f"VESC остановил пробу: {lines[-1]}")
            if lines[-1].startswith("Done."):
                break
        elif reply[0] == COMM_PLOT_SET_GRAPH:
            graph = reply[1]
        elif reply[0] == COMM_PLOT_DATA and graph == HALL_GRAPH and len(reply) >= 9:
            angle, state = (can_tool.float32_auto(raw) for raw in struct.unpack(">II", reply[1:9]))
            points.append((angle, int(round(state))))
    if not points:
        raise ValueError(f"прошивка не прислала точек: {lines}")
    firmware = [line for line in lines if line.startswith(("Found", "Maximum"))]
    return {"current_a": current, **analyze_hall(points), "firmware": firmware}, points


def probe_duty(sock, watch, vesc_id: int, duty: float, seconds: float, settle_s: float,
               pole_pairs: int) -> Tuple[dict, List[vesc_can.VescStatus], List[Point]]:
    """Вывод, статусы и отсчёты тахометра (время, шаги)."""
    statuses: List[vesc_can.VescStatus] = []
    tachometer: List[Point] = []
    command = duty_frame(vesc_id, duty)
    try:
        started = time.monotonic()
        while time.monotonic() - started < seconds:
            set_mcconf.send_frames(sock, [command])
            for can_id, data in receive(watch, time.monotonic() + SEND_PERIOD_S):
                now = time.monotonic()
                status = vesc_can.parse_status(can_id, data, pole_pairs=1, timestamp=now)
                steps = vesc_can.parse_tachometer(can_id, data)
                if status is not None:
                    statuses.append(status)
                elif steps is not None:
                    tachometer.append((now, steps))
                elif (can_id, data) != command:
                    raise ValueError(f"колесом стала управлять другая программа: {can_id:#x}, данные {data.hex()}")
    finally:
        for _ in range(STOP_FRAMES):
            set_mcconf.send_frames(sock, [duty_frame(vesc_id, 0.0)])
            time.sleep(SEND_PERIOD_S)
    if not statuses:
        raise ValueError("VESC замолчал во время пробы")
    return {"duty": duty, **analyze_run(statuses, settle_s, tachometer, pole_pairs)}, statuses, tachometer


# ─── Командная строка ───────────────────────────────────────────────────────

def build_parser() -> argparse.ArgumentParser:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--iface", default="can0")
    common.add_argument("--ids", type=int, nargs="+", required=True, help="ID VESC на шине (робот: 49 94 81 124)")
    common.add_argument("--sender", type=int, default=can_tool.DEFAULT_SENDER_ID, help="ID инструмента на шине")
    common.add_argument("--save", help="дописать сырые точки и статусы пробы сюда, JSON по строке")
    moving = argparse.ArgumentParser(add_help=False)
    moving.add_argument("--wheels-up", action="store_true", help="подтверждаю: колёса в воздухе, рядом никого")

    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    modes = parser.add_subparsers(dest="mode", required=True)
    terminal = modes.add_parser("terminal", parents=[common], help="команда терминала, которая только читает")
    terminal.add_argument("--command", choices=READ_ONLY_TERMINAL, default="faults")
    hall = modes.add_parser("hall", parents=[common, moving], help="сектора и дребезг датчиков Холла")
    hall.add_argument("--runs", type=int, default=1, help="прогонов подряд: каждый — следующие два эл. оборота")
    hall_table = modes.add_parser("hall-table", parents=[common, moving], help="таблица холлов FOC, без записи")
    for mode in (hall, hall_table):
        mode.add_argument("--current", type=float, default=10.0, help="ток открытого контура, А")
    modes.add_parser("rl", parents=[common, moving], help="сопротивление и индуктивность обмоток")
    duty = modes.add_parser("duty", parents=[common, moving], help="постоянный duty: ток, скорость, провалы")
    duty.add_argument("--duty", type=float, default=0.03, help=f"не больше {MAX_DUTY} по модулю")
    duty.add_argument("--seconds", type=float, default=20.0, help="короче — тахометру не хватит провалов для вывода")
    duty.add_argument("--settle", type=float, default=0.7, help="разгон, который не считается, с")
    duty.add_argument("--pole-pairs", type=int, default=ROTOR_POLE_PAIRS, help="пар полюсов ротора, для мест провалов")
    return parser


def check_arguments(parser: argparse.ArgumentParser, args: argparse.Namespace) -> None:
    if args.mode != "terminal" and not args.wheels_up:
        parser.error("проба подаёт ток в мотор: колёса в воздух и --wheels-up")
    if args.mode in ("hall", "hall-table") and not 1.0 <= args.current <= MAX_CURRENT_A:
        parser.error(f"--current — от 1 до {MAX_CURRENT_A:.0f} А")
    if args.mode == "hall" and args.runs < 1:
        parser.error("--runs — не меньше 1")
    if args.mode == "duty" and not (0 < abs(args.duty) <= MAX_DUTY and args.settle < args.seconds <= MAX_SECONDS):
        parser.error(f"--duty — до {MAX_DUTY} по модулю и не ноль, --seconds — больше --settle и до {MAX_SECONDS:.0f}")
    if args.mode == "duty" and args.pole_pairs < 1:
        parser.error("--pole-pairs — не меньше 1")


def probe_motor(sock, watch, vesc_id: int, args: argparse.Namespace) -> Tuple[dict, dict]:
    """Проба, которая подаёт ток в мотор: (вывод, сырые данные)."""
    if args.mode == "hall":
        result, points = probe_hall(sock, vesc_id, args.sender, args.current)
        return result, {"points": points}
    if args.mode == "hall-table":
        payload = bytes([COMM_DETECT_HALL_FOC]) + struct.pack(">i", int(round(args.current * 1000)))
        return {"current_a": args.current, **parse_hall_table(ask(sock, vesc_id, args.sender, payload, 40.0))}, {}
    if args.mode == "rl":
        return parse_motor_rl(ask(sock, vesc_id, args.sender, bytes([COMM_DETECT_MOTOR_R_L]), 30.0)), {}
    result, statuses, tachometer = probe_duty(sock, watch, vesc_id, args.duty, args.seconds, args.settle,
                                              args.pole_pairs)
    first = statuses[0].timestamp
    return result, {"statuses": [[round(item.timestamp - first, 3), item.erpm, item.current] for item in statuses],
                    "tachometer": [[round(moment - first, 3), steps] for moment, steps in tachometer]}


def probe(vesc_id: int, args: argparse.Namespace) -> Tuple[dict, dict]:
    """Одна проба одного VESC. Сокеты открываются на пробу: в них нет ответов и кадров от прошлой."""
    with can_tool.open_socket(args.iface, args.sender) as sock:
        if args.mode == "terminal":
            return probe_terminal(sock, vesc_id, args.sender, args.command), {}
        with open_watch(args.iface, vesc_id) as watch:
            reason = refusal(watch, vesc_id)
            if reason:
                raise ValueError(reason)
            return probe_motor(sock, watch, vesc_id, args)


def run_probes(args: argparse.Namespace) -> int:
    """Все пробы по очереди, JSON по строке; сколько не вышло."""
    failures = 0
    for vesc_id in args.ids:
        for run_number in range(1, getattr(args, "runs", 1) + 1):
            raw: dict = {}
            try:
                result, raw = probe(vesc_id, args)
            except (ValueError, RuntimeError) as error:
                result = {"error": str(error)}
            failures += "error" in result
            line = {"id": vesc_id, "probe": args.mode, "run": run_number, **result}
            print(json.dumps(line, ensure_ascii=False), flush=True)
            if args.save:
                record = {"time": time.time(), **line, **raw}
                with open(args.save, "a", encoding="utf-8") as handle:
                    handle.write(json.dumps(record, ensure_ascii=False) + "\n")
            time.sleep(0.3)
    return failures


def interrupt_on_hangup() -> None:
    """Обрыв ssh и kill — тоже через finally: колесо получает ноль."""
    def stop(signum, frame):
        raise KeyboardInterrupt

    for name in ("SIGTERM", "SIGHUP"):
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), stop)


def main(argv: Optional[Iterable[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)
    check_arguments(parser, args)
    try:
        return 1 if run_probes(args) else 0
    except KeyboardInterrupt:
        print("прервано: duty кончился нулём; hall, hall-table и rl прошивка доводит до конца сама", file=sys.stderr)
        return 130


if __name__ == "__main__":
    interrupt_on_hangup()
    sys.exit(main())
