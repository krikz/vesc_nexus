# vesc_nexus

[![ROS 2 Lyrical](https://img.shields.io/badge/ROS_2-Lyrical-blue)](https://docs.ros.org/en/lyrical/)
[![ros2_control 6](https://img.shields.io/badge/ros2__control_6-SystemInterface-informational)](https://control.ros.org/master/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

**Hardware interface ros2_control для моторных контроллеров [VESC](https://vesc-project.com/) по CAN (SocketCAN).**

Плагин загружается в `controller_manager`, принимает от контроллера (например `diff_drive_controller`)
угловую скорость каждого колеса и переводит её в команды VESC, а из статусных CAN-пакетов
собирает скорость, пройденный угол, ток мотора и напряжение батареи.
Разработан для робота [Rob Box](https://github.com/krikz/rob_box_project) (4 колеса, skid-steer, Raspberry Pi 5 + MCP2515),
но не содержит ничего специфичного для него.

## Возможности

- Несколько VESC на одной шине, адресация по VESC ID, 29-битные CAN ID.
- Три режима управления, переключаются одним параметром:
  - **`duty`** — открытый контур: duty cycle по калибровке `max_rps`, компенсация мёртвой зоны `min_duty`;
  - **`speed`** — замкнутый контур в драйвере: duty по калибровке `max_rps` (с поправкой на напряжение батареи)
    плюс ограниченная поправка ПИ по eRPM из STATUS; см. «Режим speed»;
  - **`rpm`** — замкнутый контур: целевой ERPM, скорость держит PID внутри VESC.
- Учёт редуктора (`gear_ratio`) и в командах, и в обратной связи.
- Состояние по каждому колесу: `position` (рад), `velocity` (рад/с), `effort` (А); общее напряжение батареи (В) —
  `battery/voltage` и `battery/battery_voltage` (для `battery_state_broadcaster`, см. «Батарея»).
- Таймаут команд: после `command_timeout` секунд нулевой скорости фреймы не отправляются и VESC отпускает мотор.
- Сторож статусов: любой VESC молчит дольше `status_timeout` — ноль всем колёсам, назад после `status_recovery`
  ровных статусов у всех; состояние каждого VESC — в `control_msgs/HardwareStatus` (`~/hardware_status`).
- Строгая проверка конфигурации при загрузке: неверный параметр — понятная ошибка, а не тихая подмена значения.
- Фильтр ложных провалов eRPM: на медленном ходу оценка скорости от датчиков Холла на миг рушится, хотя вал крутится;
  ни регулятор, ни `/joint_states` этого не видят, см. «Поведение».
- Защита от NaN/Inf в командах и телеметрии, потокобезопасный обмен между потоком CAN и циклом управления.
- Инструменты калибровки и ручной проверки на python-can, работающие без ROS.

## Как устроено

```
controller_manager (update_rate, например 50 Гц)
 └─ VescSystemHardwareInterface         read() / write()
     ├─ VescHandler  × N joint          рад/с ↔ duty | ERPM, разбор STATUS-пакетов
     └─ CanInterface                    SocketCAN RAW, поток приёма
          └─ can0 ──── VESC id 49, 94, 81, 124 …
```

Поток приёма CAN раскладывает статусы по обработчикам (по VESC ID); цикл управления читает
снимок состояния и отправляет команды. Пересчёт:

| Направление | Формула |
|---|---|
| Команда, об/с мотора | `motor_rps = ω / 2π × gear_ratio` |
| Режим `duty` | `duty = motor_rps / max_rps`, затем при `min_duty > 0`: `\|duty\| → min_duty + \|duty\| × (1 − min_duty)` |
| Режим `speed` | `duty = ω / ω_max + kp·e + ∫ki·e dt`, `ω_max = 2π·max_rps / gear_ratio × U_bat / max_rps_voltage`, `e = (ω_ожид − ω_изм) / ω_max` |
| Режим `rpm` | `ERPM = motor_rps × pole_pairs × 60` |
| Обратная связь | `ω = ERPM / pole_pairs × 2π / 60 / gear_ratio` (в ложном провале eRPM — прежняя `ω`); `position = ∫ ω dt` по реальным интервалам между STATUS |

`ω` — угловая скорость колеса (рад/с), `pole_pairs = poles / 2`. Радиус колеса плагину не нужен:
он сокращается в формулах, а в метры скорость переводит контроллер (`diff_drive_controller/wheel_radius`).

## Состав репозитория

```
vesc_nexus/
├── src/vesc_msgs/                 сообщение VescState (телеметрия VESC)
├── src/vesc_nexus/
│   ├── include/vesc_nexus/
│   │   ├── can_interface.hpp      SocketCAN: сокет, поток приёма, отправка
│   │   ├── message_translator.hpp протокол VESC: кодирование команд, разбор статусов
│   │   ├── vesc_handler.hpp       один VESC: пересчёт команд и телеметрии
│   │   ├── speed_dip_filter.hpp   ложные провалы eRPM от датчиков Холла
│   │   ├── wheel_speed_regulator.hpp   регулятор режима speed
│   │   ├── wheel_telemetry.hpp    сводка колёс в журнал
│   │   └── vesc_system_hardware_interface.hpp   плагин ros2_control
│   ├── src/                       реализация
│   ├── test/                      gtest без железа: протокол, обработчик, регулятор, фильтр, цикл ros2_control
│   ├── tools/                     калибровка и ручная проверка (python-can), см. tools/README.md
│   ├── vesc_nexus_plugins.xml     описание плагина для pluginlib
│   ├── CMakeLists.txt
│   └── package.xml
├── pytest.ini                     тесты инструментов
├── LICENSE
└── README.md
```

## Требования

- ROS 2 Lyrical, `ros2_control` 6 (`hardware_interface`, `controller_manager`), `pluginlib`.
  Версия для ROS 2 Humble (ros2_control 2.x) — метка [`humble-last`](https://github.com/krikz/vesc_nexus/tree/humble-last).
- Linux с SocketCAN: MCP2515 (SPI), USB-CAN, встроенный контроллер; скорость шины у всех участников одна (на Rob Box — 500 кбит/с).
- VESC с включённой CAN-телеметрией. В VESC Tool → *App Settings → General*:
  - **CAN Status Message Mode** = `CAN_STATUS_1_2_3_4_5` — пакет STATUS_5 нужен для `battery/voltage`;
    без него напряжение останется 0 (на Rob Box на 2026-10-24 включены только 1–4);
  - **CAN Status Rate** ≥ `update_rate` контроллера (50 Гц достаточно);
  - уникальный **VESC ID** у каждого контроллера, **Send CAN status** включён.
- Для инструментов: Python 3.9+, `python-can`, `pyyaml`.

## Сборка и тесты

```bash
cd ~/ros2_ws/src && git clone https://github.com/krikz/vesc_nexus.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select vesc_msgs vesc_nexus
colcon test  --packages-select vesc_nexus && colcon test-result --verbose
```

Юнит-тесты не требуют CAN-устройства. Тесты инструментов:

```bash
cd src/vesc_nexus && python3 -m pytest -v
```

В Rob Box пакет собирается в образ `ros2-control` (см. `docker/main/ros2_control/Dockerfile` родительского проекта),
где уже стоят `ros-lyrical-ros2-control`, `ros-lyrical-hardware-interface` и `can-utils`.

## Настройка

Плагин конфигурируется в блоке `<ros2_control>` URDF/xacro. Полный рабочий пример для Rob Box —
`src/rob_box_description/urdf/rob_box_ros2_control.xacro` в родительском проекте.

```xml
<ros2_control name="VescSystem" type="system">
  <hardware>
    <plugin>vesc_nexus/VescSystemHardwareInterface</plugin>
    <param name="can_interface">can0</param>
    <param name="control_mode">duty</param>      <!-- duty | rpm -->
    <param name="gear_ratio">2.17</param>         <!-- motor_rps / wheel_rps -->
    <param name="min_duty">0.05</param>           <!-- только для duty -->
    <param name="command_timeout">0.5</param>     <!-- с -->
    <param name="status_timeout">0.1</param>      <!-- с: VESC молчит дольше — ноль всем колёсам -->
    <param name="status_recovery">0.5</param>     <!-- с ровных статусов до возврата -->
    <param name="status_publish_rate">1.0</param> <!-- Гц, ~/hardware_status (ros2_control) -->
  </hardware>

  <joint name="left_front_wheel_joint">
    <command_interface name="velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
    <param name="can_id">49</param>
    <param name="poles">30</param>
    <param name="max_rps">12.2</param>            <!-- обязателен в режиме duty -->
  </joint>
  <!-- … остальные колёса -->
</ros2_control>
```

### Параметры `<hardware>`

| Параметр | Обязателен | По умолчанию | Описание |
|---|---|---|---|
| `can_interface` | да | — | Имя SocketCAN-интерфейса (`can0`). |
| `control_mode` | нет | `duty` | `duty` — открытый контур; `speed` — регулятор скорости в драйвере; `rpm` — PID скорости в VESC. |
| `gear_ratio` | нет | `1.0` | Передаточное число редуктора, `> 0`. Применяется к командам и обратной связи. |
| `min_duty` | нет | `0.0` | Минимальный duty для срыва с места, `[0, 1)`. Только `duty`; в `speed` не применяется. |
| `max_rps_voltage` | нет | — | Режим `speed`: напряжение батареи (В), при котором снят `max_rps`. Задан — прямая связь масштабируется на `U_bat / max_rps_voltage` (в пределах 0,5–1,5); нет — без поправки. |
| `speed_kp` | нет | `0.1` | Режим `speed`: пропорциональная часть, `[0, 10]`. |
| `speed_ki` | нет | `3.0` | Режим `speed`: интегральная часть, 1/с, `[0, 100]`. |
| `speed_integral_limit` | нет | `0.05` | Режим `speed`: потолок поправки интеграла, доля duty, `[0, 1]`. Заклинившее колесо больше не получит. |
| `speed_response_time` | нет | `0.08` | Режим `speed`: постоянная времени ожидаемого отклика колеса, с, `[0, 5]`. Ошибка считается от ожидаемой скорости, поэтому разгон идёт без перерегулирования. |
| `speed_dip_hold` | нет | `0.25` | Режимы `duty` и `speed`: сколько секунд держать прежнюю скорость, когда eRPM ложно провалился (см. «Ложные провалы eRPM»), `[0, 1]`; 0 — верить каждому замеру. |
| `telemetry_log_period` | нет | `15` | Сводка колёс в журнал (строка logfmt `wheel_telemetry …`) раз в столько секунд хода, `[0, 3600]`; 0 — выключена. Стоящий робот журнал не пишет. |
| `command_timeout` | нет | `0.5` | Секунды нулевой команды, после которых фреймы не отправляются. |
| `status_timeout` | нет | `0.1` | Секунды без статусов (любой из STATUS 1/2/4/5) от любого VESC, после которых всем колёсам уходит ноль (VESC шлют ~50 Гц: 0.1 с — около пяти пропусков). |
| `status_recovery` | нет | `0.5` | Секунды ровных статусов у всех VESC, после которых команды снова исполняются. |
| `can_rx_priority` | нет | `49` | Приоритет `SCHED_FIFO` потока приёма CAN (0–98; 0 — обычный поток). Ниже цикла `controller_manager` (50): под нагрузкой статусы не опаздывают. Без права на реальное время — предупреждение и обычный поток. |
| `status_publish_rate` | нет | `0` | Параметр ros2_control: частота `control_msgs/HardwareStatus` в `~/hardware_status`, Гц; 0 — не публиковать. |

### Параметры `<joint>`

| Параметр | Обязателен | Описание |
|---|---|---|
| `can_id` | да | VESC ID, `0..254`. |
| `poles` | да | Число полюсов мотора, `≥ 2`; `pole_pairs = poles / 2`. |
| `max_rps` | в режимах `duty` и `speed` | Обороты вала мотора в секунду при duty = 100 %. Измеряется `tools/calibrate_max_rpm.py`. В режиме `rpm` не используется. |

Параметры прежних версий `publish_rate`, `wheel_radius` (в `<hardware>` и `<joint>`) и `min_erpm`
принимаются, но ни на что не влияют; при загрузке об этом пишется предупреждение.
Ошибка в любом параметре (отсутствует, не число, вне диапазона) — `on_init` возвращает `ERROR`
с указанием параметра, компонент не стартует.

### Интерфейсы

| Интерфейс | Единицы | Источник |
|---|---|---|
| `<joint>/velocity` (command) | рад/с колеса | контроллер |
| `<joint>/position` (state) | рад колеса | интеграл скорости по CAN STATUS |
| `<joint>/velocity` (state) | рад/с колеса | CAN STATUS, ERPM |
| `<joint>/effort` (state) | А, ток мотора | CAN STATUS |
| `battery/voltage` (state) | В | минимум ненулевых `voltage_input` по всем VESC (CAN STATUS_5) |
| `battery/battery_voltage` (state) | В | то же значение под именем режима `batteries` у `battery_state_broadcaster` |

### Батарея

`battery_state_broadcaster` из ros2_controllers 6.x (Lyrical) читает `<батарея>/battery_voltage` в режиме
`batteries`. Устаревший режим `sensor_name` (интерфейс `<датчик>/voltage`) в 6.11 из YAML не настроить: параметр
`batteries` обязателен, а пустой список `[]` парсер параметров ROS 2 не принимает. Конфигурация:

```yaml
battery_state_broadcaster:
  ros__parameters:
    batteries: [battery]
    battery:
      power_supply_technology: 2  # Li-ion
```

### Контроллер

Минимальная конфигурация `diff_drive_controller`:

```yaml
controller_manager:
  ros__parameters:
    update_rate: 50
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    diff_drive_controller:
      type: diff_drive_controller/DiffDriveController

diff_drive_controller:
  ros__parameters:
    left_wheel_names:  [left_front_wheel_joint, left_rear_wheel_joint]
    right_wheel_names: [right_front_wheel_joint, right_rear_wheel_joint]
    wheel_separation: 1.11     # эффективная колея skid-steer, калибруется по повороту
    wheel_radius: 0.1143       # м — единственное место, где задаётся радиус
    cmd_vel_timeout: 0.5
    open_loop: true            # одометрия от команд; false — от обратной связи VESC
    position_feedback: false
```

С `open_loop: true` (так настроен Rob Box) одометрия считается из команд, а `position`/`velocity`
от VESC идут только в `/joint_states`. Для одометрии по обратной связи поставьте `open_loop: false`,
`position_feedback: true` и убедитесь, что `gear_ratio` и `poles` заданы верно.

## Поведение

- **Старт.** `on_init` читает и проверяет параметры и создаёт обработчики; `on_configure` открывает CAN;
  `on_deactivate`/`on_shutdown` отправляют нулевую скорость и закрывают CAN.
- **Таймаут команд.** Пока от контроллера идёт ненулевая скорость — команды уходят каждый цикл.
  Когда скорость стала нулевой, ещё `command_timeout` секунд отправляется явный ноль (VESC тормозит),
  затем отправка прекращается и VESC по своему таймауту отпускает мотор. Переходы логируются один раз.
- **Сторож статусов.** Возраст последнего STATUS каждого VESC (не раньше активации: на первый пакет даётся
  `status_timeout`). Если любой молчит дольше `status_timeout` (обрыв CAN, VESC без питания), `write()` исполняет
  ноль на всех колёсах — по правилам таймаута команд: явные нули, потом тишина; команда в интерфейсе остаётся
  контроллеру. В журнале одна строка ERROR (какой VESC, сколько мс). Назад — после `status_recovery` ровных
  статусов у всех, строка WARN. `read()`/`write()` при этом возвращают `OK`: `ERROR` перевёл бы компонент в ERROR
  до ручного перезапуска. Без сторожа VESC держит последнюю команду до своего `timeout_msec` (1 с у Rob Box).
- **HardwareStatus.** При `status_publish_rate > 0` ros2_control публикует `control_msgs/HardwareStatus`: устройство
  на joint (`device_id` — имя joint, `model` — `CAN id N`), `health_status` OK/ERROR и `connectivity_status`
  UP/DOWN по возрасту статусов, `state_details`: `status_age_ms`, `fail_stop`. Пока компонент не активен — UNKNOWN.
- **Режим speed.** Каждый цикл `write()` на колесо: прямая связь `ω / ω_max` (калибровка `max_rps`, при заданном
  `max_rps_voltage` — с поправкой на нынешнее напряжение батареи) плюс поправка ПИ по разнице ожидаемой и измеренной
  (eRPM из STATUS) скорости. Ожидаемая — команда через первый порядок `speed_response_time`: пока колесо разгоняется
  как положено, интеграл не копится. Поправка интеграла ограничена `speed_integral_limit`; знак duty всегда как у
  команды (тормозит противо-ЭДС). Нулевая команда, сторож статусов и активация сбрасывают регулятор. Интеграл у
  потолка дольше 1 с — строка WARN в журнал (не чаще раза в 30 с): колесо тугое, заклинено или `max_rps` завышен.
  Модель колеса для тестов и чисел по умолчанию снята на Rob Box: `test/test_wheel_speed_regulator.cpp`.
  Прямая связь должна быть близка к правде: поправка ограничена, и при `max_rps`, завышенном вдвое, колесо выше
  ~0,2 м/с команду не догонит (будет WARN). `max_rps` для `speed` — наклон `tools/check_linearity.py` (об/мин на
  единицу duty / 60) при напряжении `max_rps_voltage`. На Rob Box: VESC дают 7050–8530 eRPM на единицу duty при 41 В
  (`max_rps` 7,8–9,5), а прежние 16,18 для `duty` завышены в 1,8 раза — там это прикрывала добавка `min_duty`.
- **Ложные провалы eRPM.** Мотор с датчиками Холла на медленном ходу (на Rob Box — до ~360 eRPM, 0,1 м/с) время от
  времени показывает провал: eRPM в STATUS падает до 10–50 % и возвращается за 0,1–0,2 с, а вал крутится ровно —
  тахометр в STATUS_5 шагов не теряет. Фронт одного датчика приходит позже, чем ждёт прошивка (FW 6.05): угол встаёт на
  краю сектора, и защита ФАПЧ обрезает её скорость. Регулятор провалу верил и добавлял ход: на Rob Box два колеса из
  четырёх шли на 6–19 % быстрее команды 0,03–0,05 м/с, рывками.
  Провал — замер ниже 70 % средней скорости пяти последних при той же команде (duty не ниже 80 % прежнего), на скорости
  60–400 eRPM; конец провала — замер не ниже 85 %. Всё это время, но не дольше `speed_dip_hold`, `velocity` и `position`
  считаются от прежней скорости, а регулятор держит набранную поправку, будто замера нет. Команду сбавили или сняли —
  замеру верят сразу; колесо и правда заклинило — через `speed_dip_hold`. В режиме `rpm` фильтра нет: duty там задаёт
  VESC. Счёт провалов — `<колесо>_dips` в сводке колёс, виновный датчик находит `tools/motor_probe.py`.
- **Сводка колёс в журнал.** Раз в `telemetry_log_period` секунд, если колёса крутились хотя бы 1 с: строка logfmt
  `wheel_telemetry window_s=15.0 moving_s=12.3 vbat=40.9 left_front_w=1.750 left_front_wmax=… left_front_i=… left_front_ipk=…
  left_front_duty=… left_front_corr=+0.0002 left_front_sat=0.00 left_front_dips=0 …` — по колесу (имя joint без `_wheel_joint`): средняя и
  наибольшая |скорость| (рад/с), средний ток (А; тянет — плюс, тормозит — минус, и вперёд, и назад) и пик |тока|, средний |duty| из STATUS,
  в режиме `speed` — средняя поправка регулятора и доля времени у потолка, `dips` — сколько было ложных провалов eRPM
  (`speed_dip_hold=0` — поля нет). В Loki/Grafana: `{container="ros2-control"} |= "wheel_telemetry" | logfmt`.
  Тугое колесо видно по току и поправке.
- **Напряжение батареи.** Минимум среди VESC, приславших ненулевое напряжение; пока не прислал никто — держится прошлое значение.
- **Позиция.** Интегрируется по реальным интервалам между STATUS-пакетами; интервалы длиннее 0.5 с (пауза, потеря связи) не учитываются.
- **Телеметрия.** Фреймы с 11-битным ID, от чужих VESC и неизвестных пакетов игнорируются; короткие фреймы отбрасываются.

## Калибровка (режим `duty`)

1. Робот на подставке, контейнер `ros2-control` остановлен, `can0` поднят.
2. `max_rps`: `tools/calibrate_max_rpm.py --vesc-ids 49 94 81 124 --pole-pairs 15` → значения в `<param name="max_rps">`.
3. `gear_ratio`: при `min_duty = 0` проехать 1 м по команде, измерить рулеткой;
   `gear_ratio_new = gear_ratio_old / (физ. расстояние / ожидаемое)`. Повторять до ±5 %.
4. `min_duty`: минимальный duty, при котором робот трогается с пола; обычно 0.03–0.08. Завышенное значение искажает малые скорости.
5. Проверить линейность: `tools/check_linearity.py --vesc-id 49 --pole-pairs 15`; при R² < 0.95 рассмотрите `control_mode=rpm`.

Подробности и остальные инструменты — [`src/vesc_nexus/tools/README.md`](src/vesc_nexus/tools/README.md).

## Диагностика

```bash
ip -details -statistics link show can0        # state UP, ERROR-ACTIVE, нет bus-off и роста errors
candump can0                                  # 00000931 = пакет 0x09 (STATUS) от VESC 0x31 (49)
ros2 control list_hardware_components -v      # VescSystem: active, интерфейсы available/claimed
ros2 topic echo /joint_states                 # velocity ≠ 0 при вращении колёс
ros2 topic echo /vescsystem/hardware_status   # при status_publish_rate > 0: health, связь, возраст статусов
```

| Симптом | Причина и решение |
|---|---|
| `Invalid ros2_control configuration: joint … parameter max_rps is required` | Режим `duty` без калибровки. Добавьте `max_rps` или переключитесь на `rpm`. |
| `CAN interface 'can0' not found` | Интерфейс не поднят: `sudo ip link set can0 up type can bitrate 500000`. |
| `write('can0') failed: No buffer space available` | Нет терминаторов 120 Ом, VESC обесточены или не отвечают (ACK). |
| `velocity` в `/joint_states` всегда 0 | VESC не шлют STATUS: включите CAN Status Message Mode и проверьте VESC ID в `candump`. |
| `No status from VESC … zero to every wheel` | Нет статусов от этого VESC дольше `status_timeout`: питание VESC, разъём CAN, VESC ID; колёса стоят, пока статусы не вернутся на `status_recovery`. Разово на старте стека под нагрузкой — поток приёма опоздал: проверьте, что в журнале есть «receive thread SCHED_FIFO» (нужны права реального времени у контейнера). |
| `receive thread stays SCHED_OTHER` | У процесса нет права на реальное время (`CAP_SYS_NICE`/`rtprio`): поток приёма CAN — обычный, под нагрузкой статусы могут опаздывать. |
| `battery/voltage` (и `battery/battery_voltage`) всегда 0 | Не включён STATUS_5 (режим `CAN_STATUS_1_2_3_4_5`). |
| Робот едет быстрее/медленнее команды | Неверный `gear_ratio` или `max_rps`; см. «Калибровка». |
| `<колесо>_dips` в сводке колёс — десятки за окно | Датчик Холла этого мотора опаздывает: разъём датчиков, сам датчик; какой — `tools/motor_probe.py`. Езду это не портит: см. «Ложные провалы eRPM». |
| Дрожание на малых оборотах в режиме `rpm` | Настройте PID скорости в VESC Tool или перейдите на `speed` (регулятор в драйвере, duty не уходит ниже прямой связи). |
| `speed regulator at its limit` | Режим `speed`: колесо не выходит на команду даже с полной поправкой — тугое или заклиненное колесо, перегруз, завышенный `max_rps`. |

## Протокол CAN

CAN ID = `(packet_id << 8) | vesc_id`, расширенный (29-битный) формат, все числа big-endian.

| Пакет | ID | Направление | Содержимое |
|---|---|---|---|
| `SET_DUTY` | 0 | → VESC | `int32 duty × 100000` |
| `SET_RPM` | 3 | → VESC | `int32 ERPM` (клампится ±23250) |
| `STATUS` | 9 | ← VESC | `int32 ERPM`, `int16 ток мотора × 10`, `int16 duty × 1000` |
| `STATUS_2` | 14 | ← VESC | `int32 Ah × 1e4`, `int32 Ah заряжено × 1e4` |
| `STATUS_4` | 16 | ← VESC | `int16 t° FET × 10`, `int16 t° мотора × 10`, `int16 входной ток × 10`, `int16 PID-позиция × 50` |
| `STATUS_5` | 27 | ← VESC | `int32 тахометр`, `int16 напряжение × 10` |

`STATUS_3` (Wh) и `STATUS_6` (ADC/PPM) принимаются и игнорируются. Инструменты дополнительно используют `SET_POS` (4).

## Разработка

- Код плагина — C++17, предупреждения `-Wall -Wextra -Wpedantic`; логика протокола и пересчёта вынесена в
  `message_translator` и `VescHandler` и покрыта gtest без железа.
- Инструменты — Python, общий модуль `tools/vesc_can.py`; чистые функции покрыты pytest.
- Перед PR: `colcon build && colcon test` и `python3 -m pytest`; к PR прикладывайте вывод.
- Версия пакета — в `src/vesc_nexus/package.xml`; изменения параметров конфигурации описывайте в README.

## Лицензия и благодарности

MIT, см. [LICENSE](LICENSE).

- Сообщение `VescState` основано на пакете `vesc_msgs` из [f1tenth/vesc](https://github.com/f1tenth/vesc).
- Протокол CAN — по прошивке [vedderb/bldc](https://github.com/vedderb/bldc) Бенджамина Веддера.
