# Инструменты калибровки и ручной проверки VESC

Скрипты работают **напрямую по CAN через python-can**, без ROS и без controller_manager.
Остановите контейнер `ros2-control` (или любой другой процесс, который шлёт команды в `can0`),
иначе команды будут конфликтовать.

```bash
pip install python-can pyyaml          # matplotlib — опционально, для графика линейности
sudo ip link set can0 up type can bitrate 500000
```

| Скрипт | Назначение | Результат |
|---|---|---|
| `calibrate_max_rpm.py` | Максимальные обороты вала при duty = 100 % | `max_rps` для каждого joint (режим `duty`) |
| `check_linearity.py` | Насколько линейна зависимость duty → обороты | R², CSV/JSON, график |
| `rpm_control.py` | Ручная проверка режима RPM (PID внутри VESC) | Точность и стабильность удержания оборотов |
| `position_control.py` | Ручная проверка позиционирования | Время отклика, удержание позиции |
| `vesc_can.py` | Общий модуль протокола и шины | Используется всеми скриптами, покрыт тестами |
| `read_app_timeout.py` | Таймаут команд в прошивке (`timeout_msec`, `timeout_brake_current`) — **только запрос настроек, без команд мотору** | JSON на VESC; `ros2-control` останавливать не нужно |
| `read_mcconf.py` | Настройки мотора (`mc_configuration`): режим датчика FOC, таблица холлов, порог интерполяции, R/L/поток — **только запрос**, разбор по `confgenerator.c` прошивки | JSON на VESC; `ros2-control` останавливать не нужно |
| `set_mcconf.py` | **Запись** полей `mc_configuration` во флеш VESC (`COMM_SET_MCCONF`): копия, сверка до и после, откат из копии; без `--confirm` — сухой прогон | JSON на VESC; колёса должны стоять |
| `motor_probe.py` | Колесо идёт рывками, греется или тугое: датчики Холла по секторам, провалы скорости на постоянном duty, R/L обмоток, журнал ошибок VESC — **мотор крутится**, настройки не меняются | JSON на пробу; колёса в воздухе, `ros2-control` останавливать не нужно |

Во всех скриптах обороты **механические** (вал мотора): `rpm = ERPM / pole_pairs`,
где `pole_pairs = число полюсов / 2`.

Rob Box: `max_rps` откалиброван с `--pole-pairs 15`, и драйвер считает с ним же и с передаточным числом 2,877. Верно
их произведение, 43,16 электрического оборота на оборот колеса; сами числа другие — 10 пар полюсов и ≈ 4,32: провалы
скорости и дребезг датчиков повторяются каждые 10 электрических оборотов (krikz/rob_box_project#6750). На скорость и
путь это не влияет. Менять — только всё сразу: 10 пар, 4,316 и `max_rps` × 1,5.

## Безопасность

- Робот на подставке, колёса не касаются пола.
- E-STOP под рукой; `Ctrl+C` останавливает мотор (скрипты шлют 0 при выходе).
- Начинайте с малых значений: duty ≤ 0.1, обороты 10–30 об/мин.

## read_app_timeout.py

```bash
ssh ros2@<Main Pi> 'python3 - --ids 49 94 81 124' < read_app_timeout.py   # прямо на плате, без python-can
python3 read_app_timeout.py --dry-run --ids 49                              # только показать кадр запроса
```

Драйвер ros2_control после `command_timeout` перестаёт слать кадры, и мотор отпускает уже прошивка, по своему
`timeout_msec`. Если процесс драйвера умер посреди ненулевой команды, колесо крутится до этого таймаута; при
`timeout_msec = 0` таймаута нет вовсе. Скрипт шлёт каждому VESC по одному кадру `PROCESS_SHORT_BUFFER` с
`COMM_GET_APPCONF` — запрос настроек, как VESC Tool, — и собирает ответ (`FILL_RX_BUFFER`, CRC16). Сверяет
`controller_id` с опрошенным ID. Команд duty, тока, RPM и позиции нет, поэтому `ros2-control` можно не
останавливать: ответ адресован ID инструмента (`--sender`, по умолчанию 253), и драйвер чужие кадры пропускает.

## calibrate_max_rpm.py

```bash
python3 calibrate_max_rpm.py --vesc-ids 49 94 81 124 --pole-pairs 15 [--can-interface can0] [--output calibration_results.yaml]
```

Для каждого VESC поднимает duty шагами по 5 %, ждёт 1 с стабилизации, усредняет статусы за 0.5 с и
останавливается, когда прирост оборотов меньше 5 об/мин (насыщение) или duty достиг 100 %.
Повторяет в обратном направлении. Результат — среднее по направлениям:

```
📋 В ros2_control xacro, для каждого joint:
   can_id=49: <param name="max_rps">12.20</param>
```

Если VESC не прислал ни одного статуса за окно измерения, скрипт предупреждает:
это не «0 об/мин», а неверный ID или проблема с шиной. После 10 ошибок CAN подряд работа прерывается.

## check_linearity.py

```bash
python3 check_linearity.py --vesc-id 49 --pole-pairs 15 [--duty-step 0.01] [--duty-max 1.0] [--both-directions]
```

Режим `duty` в драйвере предполагает линейность `duty = motor_rps / max_rps`.
`R² > 0.95` — допущение выполняется. Иначе либо используйте `control_mode=rpm`,
либо калибруйте `max_rps` в рабочем диапазоне скоростей, а не на насыщении.

Выход: `linearity_vesc49_forward.{csv,json}`, `linearity_vesc49.png`.

## rpm_control.py

```bash
python3 rpm_control.py --vesc-id 49 --pole-pairs 15 --interactive      # r <об/мин>, d <duty>, s, m [с], q
python3 rpm_control.py --vesc-id 49 --pole-pairs 15 --test-sequence    # 30→60→100→150→…→−100→0, по 3 с
python3 rpm_control.py --vesc-id 49 --pole-pairs 15 --rpm 100          # удерживать 10 с и показать статистику
```

Хорошие признаки: ошибка < 5 %, разброс < 10 % от цели, duty меняется плавно.
Ошибка > 10 % или рывки на низких оборотах — нужна настройка PID скорости в VESC Tool
(и для режима `rpm` в ros2_control тоже).

## position_control.py

```bash
python3 position_control.py --vesc-id 49 --pole-pairs 15 --interactive   # p <град>, r <град>, rev <n>, z, m [с], q
python3 position_control.py --vesc-id 49 --pole-pairs 15 --degrees 360
python3 position_control.py --vesc-id 49 --pole-pairs 15 --revolutions 5
```

Требует включённого позиционного режима в VESC (PID position). Драйвер ros2_control
позиционирование не использует; скрипт нужен для проверки механики и энкодера.

## Тесты

Чистые функции протокола (кодирование команд, разбор статуса) и учёт ошибок шины
покрыты тестами без железа и без python-can:

```bash
cd <repo>
python3 -m pytest -v
```

## read_mcconf.py

```bash
ssh ros2@<Main Pi> 'python3 - dump --ids 49 94 81 124' < read_mcconf.py > mcconf.jsonl   # нужен read_app_timeout.py рядом
curl -O https://raw.githubusercontent.com/vedderb/bldc/release_6_05/confgenerator.c        # версия — из поля fw dump
curl -O https://raw.githubusercontent.com/vedderb/bldc/release_6_05/confgenerator.h
python3 read_mcconf.py decode mcconf.jsonl --confgenerator confgenerator.c --header confgenerator.h \
    --fields motor_type foc_sensor_mode foc_hall_interp_erpm 'foc_hall_table[*]' foc_motor_flux_linkage
```

`dump` шлёт каждому VESC `COMM_FW_VERSION` и `COMM_GET_MCCONF` (кадр `PROCESS_SHORT_BUFFER`, как VESC Tool) и печатает
сырой ответ в hex; длинный ответ (~480 байт) при потере кадра запрашивается ещё раз. `decode` разбирает его по
`confgenerator_serialize_mcconf` той же версии прошивки: подпись `MCCONF_SIGNATURE` и длина должны сойтись до байта,
и конфиг собирается обратно байт в байт — иначе ошибка. Исходник прошивки (GPL) в репозиторий не кладётся.

Rob Box, 21.12.2026: прошивка 6.05, плата `60`; все четыре — FOC по датчикам Холла (`foc_sensor_mode` 2) с
`foc_hall_interp_erpm` 150. Ниже 150 eRPM (≈ 0,04 м/с колеса) угол ротора — ступенями по 60°: колесо идёт рывками
(krikz/rob_box_project#6733).

## set_mcconf.py

**Меняет настройку мотора во флеше VESC — только по слову владельца робота, колёса стоят.**

```bash
python3 set_mcconf.py --ids 49 94 81 124 --set foc_hall_interp_erpm=50 --expect foc_hall_interp_erpm=150 \
    --confgenerator confgenerator.c --header confgenerator.h --backup mcconf_backup.jsonl          # сухой прогон
python3 set_mcconf.py ... --confirm                                                                # запись
python3 set_mcconf.py --ids 49 --restore mcconf_backup.jsonl --backup mcconf_backup2.jsonl ... --confirm   # откат
```

Перед записью конфиг читается и дописывается в `--backup`; нынешние значения сверяются с `--expect`; меняются
только байты названных полей. Буфер уходит кадрами `FILL_RX_BUFFER(_LONG)` + `PROCESS_RX_BUFFER` с CRC16, как
`comm_can_send_buffer` прошивки, — недошедший кадр VESC отбросит. После подтверждения конфиг читается снова и
сверяется с записанным. Пока VESC применяет настройку, его статусы молчат ~0,1 с: сторож статусов vesc_nexus даст
стоп всем колёсам на 0,5 с.

## motor_probe.py

**Крутит моторы: колёса в воздухе, рядом никого.** Без `--wheels-up` инструмент отвечает только командой `terminal`.
Рядом должны лежать `read_app_timeout.py`, `read_mcconf.py`, `set_mcconf.py` и `vesc_can.py`; python-can не нужен.

```bash
python3 motor_probe.py terminal --ids 49 94 81 124 --command faults           # журнал ошибок VESC, только чтение
python3 motor_probe.py duty --ids 49 94 81 124 --duty 0.03 --wheels-up        # скорость, ток, провалы скорости
python3 motor_probe.py hall --ids 49 --runs 5 --wheels-up --save hall.jsonl   # сектора и дребезг датчиков, ~20 с на прогон
python3 motor_probe.py rl --ids 49 94 81 124 --wheels-up                      # сопротивление и индуктивность обмоток
python3 motor_probe.py hall-table --ids 49 --wheels-up                        # сравнить с foc_hall_table из read_mcconf.py
```

| Что видно | Что это значит |
|---|---|
| `duty`: `verdict` «ошибается оценка скорости» | Колесо идёт ровно, врёт eRPM в STATUS: у магнитов из `rotor_places` фронт датчика опаздывает (по модели прошивки — на ~15°). Чинить нечего, но регулятору скорости и всему, что считает по eRPM, на этом ходу такой скорости верить нельзя |
| `duty`: `verdict` «колесо и правда замедляется» | Ток в провалах (`current_in_dips_a`) выше среднего: тугое место, обмотка, пайка фаз, драйвер. Дальше — `rl` и сравнение с соседними колёсами |
| `duty`: провалов нет, ток выше, чем у соседних колёс | Колесо тугое: подшипник, редуктор, намотанный мусор |
| `hall`: `bounces` не пуст | Дребезг фронта: разъём и провод датчиков, слабое поле части магнитов. `--runs 5` проходит весь оборот мотора (10 пар полюсов, по два электрических оборота на прогон): дребезг в одном месте — магниты, везде — провод |
| `hall`: `states` содержит 0 или 7 либо их меньше шести | Обрыв линии или питания датчиков |

Откуда ложный провал: фронт датчика опоздал — угол ротора у прошивки ждёт его на краю сектора, быстрая оценка скорости
падает к нулю, и защита ФАПЧ (`pll wind-up protection`, `mcpwm_foc.c` 6.05) обрезает по ней скорость, которую шлёт
STATUS; обратно та растёт ~70 мс. Чем медленнее ход, тем провал глубже; выше ~360 eRPM их нет. Тахометр (STATUS_5)
считает шаги самого ротора: если за провалы он ушёл вперёд интеграла eRPM, колесо не останавливалось.
`rotor_places` — пара полюсов от включения VESC: между пробами сравнимы, после перезапуска VESC — нет.

Дребезг прошивка сама не различает: `hall_analyze` берёт первые семь переходов, три перехода на одном фронте сдвигают
счёт, и она пишет «The hall sensors are significantly misaligned». Поэтому сектора считает инструмент, а ответ прошивки
печатается рядом в поле `firmware`.

Перед пробой инструмент 0,6 с слушает шину и отказывается, если VESC молчит, колесо крутится или кто-то шлёт ему
команды, хотя бы нули. `ros2-control` можно не останавливать: стоящему колесу драйвер не шлёт ничего, а если начнёт —
`duty` остановится. `duty` кончается нулём и при Ctrl+C; `hall`, `hall-table` и `rl` прошивка доводит до конца сама.

Rob Box, 22.12.2026, колёса в воздухе, duty 0,03, 30 с: VESC 94 — 217 eRPM, 0,32 А, провалов нет; VESC 49 — 12
провалов, 11 из них в одном месте ротора, раз в 10 электрических оборотов; VESC 124 — 38 провалов в пяти местах. У
обоих «ошибается оценка скорости»: тахометр ушёл вперёд на 2,3 и 6,7 эл. оборота, ток в провалах не вырос
(krikz/rob_box_project#6750).
