#include "vesc_nexus/vesc_system_hardware_interface.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "vesc_nexus/message_translator.hpp"

namespace vesc_nexus {
namespace {

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Params = std::unordered_map<std::string, std::string>;

rclcpp::Logger logger() { return rclcpp::get_logger("VescSystemHardwareInterface"); }

/// Команды по модулю меньше этого считаются нулём (шум контроллера).
constexpr double kZeroVelocityThreshold = 1e-3;  // рад/с

/// Режим speed: поправка на напряжение батареи не уходит дальше этих долей от калибровочного (10S: 30–42 В при
/// калибровке на 41 В — 0,73–1,02); за пределами — показание напряжения, которому верить нельзя.
constexpr double kMinVoltageScale = 0.5;
constexpr double kMaxVoltageScale = 1.5;
/// Режим speed: регулятор у потолка дольше этого — строка в журнал, не чаще раза в kSaturationReportEvery.
constexpr double kSaturationReportAfter = 1.0;   // с
constexpr double kSaturationReportEvery = 30.0;  // с
/// Дольше держать прежнюю скорость в провале eRPM нельзя: столько заклинившее колесо выглядело бы едущим.
constexpr double kMaxSpeedDipHold = 1.0;  // с
/// Сводка колёс в журнал (#4283): окно по умолчанию и с какой скорости колесо считается «на ходу».
constexpr double kDefaultTelemetryPeriod = 15.0;  // с
constexpr double kTelemetryMovingSpeed = 0.05;    // рад/с колеса (≈ 6 мм/с)

const char* modeName(ControlMode mode) {
  switch (mode) {
    case ControlMode::RPM:
      return "rpm";
    case ControlMode::SPEED:
      return "speed";
    default:
      return "duty";
  }
}

[[noreturn]] void fail(const std::string& scope, const std::string& key, const std::string& why) {
  throw std::invalid_argument(scope + ": parameter " + key + " " + why);
}

const std::string& require(const Params& params, const std::string& key, const std::string& scope) {
  const auto it = params.find(key);
  if (it == params.end()) fail(scope, key, "is required");
  return it->second;
}

double toDouble(const std::string& text, const std::string& key, const std::string& scope) {
  try {
    return std::stod(text);
  } catch (const std::exception&) {
    fail(scope, key, "is not a number: " + text);
  }
}

int toInt(const std::string& text, const std::string& key, const std::string& scope) {
  try {
    return std::stoi(text);
  } catch (const std::exception&) {
    fail(scope, key, "is not an integer: " + text);
  }
}

/// Положительное конечное число; при отсутствии параметра — fallback (NaN означает «обязателен»).
double positiveDouble(const Params& params, const std::string& key, const std::string& scope, double fallback) {
  const auto it = params.find(key);
  if (it == params.end() && std::isnan(fallback)) fail(scope, key, "is required");
  const double value = (it == params.end()) ? fallback : toDouble(it->second, key, scope);
  if (!std::isfinite(value) || value <= 0.0) fail(scope, key, "must be a positive finite number");
  return value;
}

/// Неотрицательное конечное число не больше upper; при отсутствии параметра — fallback.
double boundedDouble(const Params& params, const std::string& key, const std::string& scope, double fallback,
                     double upper) {
  const auto it = params.find(key);
  if (it == params.end()) return fallback;
  const double value = toDouble(it->second, key, scope);
  if (!std::isfinite(value) || value < 0.0 || value > upper) {
    fail(scope, key, "must be in [0, " + std::to_string(upper) + "]");
  }
  return value;
}

/// Параметры прежних версий, которые больше ни на что не влияют.
void warnIgnored(const Params& params, const std::string& scope, std::initializer_list<const char*> keys) {
  for (const char* key : keys) {
    if (params.count(key) != 0) {
      RCLCPP_WARN(logger(), "%s: parameter %s is no longer used and is ignored", scope.c_str(), key);
    }
  }
}

/// Есть ли в списке интерфейсов URDF интерфейс с таким именем.
bool declares(const std::vector<hardware_interface::InterfaceInfo>& interfaces, const std::string& name) {
  return std::any_of(interfaces.begin(), interfaces.end(),
                     [&name](const hardware_interface::InterfaceInfo& item) { return item.name == name; });
}

/// Описание интерфейса double, которого нет в URDF; начальное значение 0, как у буферов прежней версии.
hardware_interface::InterfaceInfo doubleInterface(const std::string& name) {
  hardware_interface::InterfaceInfo info;
  info.name = name;
  info.data_type = "double";
  info.initial_value = "0.0";
  info.size = 1;
  return info;
}

}  // namespace

// ─── Жизненный цикл ─────────────────────────────────────────────────────────

CallbackReturn VescSystemHardwareInterface::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
  if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
  const auto& info = get_hardware_info();

  try {
    const Params& hw = info.hardware_parameters;
    const std::string scope = "<hardware>";
    warnIgnored(hw, scope, {"publish_rate", "wheel_radius"});

    const std::string can_name = require(hw, "can_interface", scope);

    ControlMode mode = ControlMode::DUTY;
    if (const auto it = hw.find("control_mode"); it != hw.end()) {
      if (it->second == "rpm" || it->second == "RPM") {
        mode = ControlMode::RPM;
      } else if (it->second == "speed" || it->second == "SPEED") {
        mode = ControlMode::SPEED;
      } else if (it->second != "duty" && it->second != "DUTY") {
        fail(scope, "control_mode", "must be duty, speed or rpm, got " + it->second);
      }
    }
    control_mode_ = mode;

    const double gear_ratio = positiveDouble(hw, "gear_ratio", scope, 1.0);
    command_timeout_ = positiveDouble(hw, "command_timeout", scope, 0.5);
    // Сторож статусов (#6619): VESC шлют STATUS ~50 Гц, 0.1 с — около пяти пропусков подряд.
    status_timeout_ = positiveDouble(hw, "status_timeout", scope, 0.1);
    status_recovery_ = positiveDouble(hw, "status_recovery", scope, 0.5);
    // Поток приёма CAN (krikz/rob_box_project#6714): SCHED_FIFO ниже цикла controller_manager (50); 0 — обычный поток.
    int can_rx_priority = kDefaultCanRxPriority;
    if (const auto it = hw.find("can_rx_priority"); it != hw.end()) {
      const double value = toDouble(it->second, "can_rx_priority", scope);
      if (!std::isfinite(value) || value != std::floor(value) || value < 0.0 || value > 98.0) {
        fail(scope, "can_rx_priority", "must be an integer in [0, 98], 0 keeps the default scheduler");
      }
      can_rx_priority = static_cast<int>(value);
    }

    double min_duty = 0.0;
    if (const auto it = hw.find("min_duty"); it != hw.end()) {
      min_duty = toDouble(it->second, "min_duty", scope);
      if (!std::isfinite(min_duty) || min_duty < 0.0 || min_duty >= 1.0) fail(scope, "min_duty", "must be in [0, 1)");
    }

    // Режим speed (krikz/rob_box_project#6733): регулятор скорости колеса в драйвере. Значения проверяются в любом
    // режиме, работают только в speed.
    WheelSpeedRegulatorConfig regulator;
    regulator.kp = boundedDouble(hw, "speed_kp", scope, regulator.kp, 10.0);
    regulator.ki = boundedDouble(hw, "speed_ki", scope, regulator.ki, 100.0);
    regulator.integral_limit = boundedDouble(hw, "speed_integral_limit", scope, regulator.integral_limit, 1.0);
    regulator.response_time = boundedDouble(hw, "speed_response_time", scope, regulator.response_time, 5.0);
    max_rps_voltage_ = hw.count("max_rps_voltage") != 0 ? positiveDouble(hw, "max_rps_voltage", scope, 1.0) : 0.0;
    // Ложные провалы eRPM (#6750): сколько держать прежнюю скорость, с; 0 — верить каждому STATUS.
    const double speed_dip_hold =
        boundedDouble(hw, "speed_dip_hold", scope, SpeedDipFilterConfig{}.hold_time, kMaxSpeedDipHold);
    // Сводка колёс в журнал (#4283): окно, с; 0 — выключена.
    const double telemetry_period = boundedDouble(hw, "telemetry_log_period", scope, kDefaultTelemetryPeriod, 3600.0);

    RCLCPP_INFO(logger(), "can_interface=%s control_mode=%s gear_ratio=%.3f min_duty=%.3f command_timeout=%.2fs",
                can_name.c_str(), modeName(mode), gear_ratio, min_duty, command_timeout_);
    if (mode == ControlMode::SPEED) {
      RCLCPP_INFO(logger(),
                  "speed regulator: kp=%.3f ki=%.2f/s integral_limit=%.3f response_time=%.3fs, max_rps measured at "
                  "%.1f V (0 = no battery voltage correction)",
                  regulator.kp, regulator.ki, regulator.integral_limit, regulator.response_time, max_rps_voltage_);
      if (min_duty > 0.0) RCLCPP_INFO(logger(), "min_duty=%.3f is not used in speed mode", min_duty);
    }
    if (mode != ControlMode::RPM) {
      RCLCPP_INFO(logger(), "speed_dip_hold=%.2fs: a false eRPM dip keeps the previous wheel speed (0 = off)",
                  speed_dip_hold);
    }
    RCLCPP_INFO(logger(), "status_timeout=%.3fs status_recovery=%.2fs: no VESC status for longer stops every wheel",
                status_timeout_, status_recovery_);

    can_ = makeCanInterface(can_name);
    can_->setReceivePriority(can_rx_priority);
    can_->setReceiveCallback([this](const can_frame& frame) {
      const uint8_t sender = vescIdFromCanId(frame.can_id);
      for (auto& handler : handlers_) {
        if (handler->getCanId() == sender) {
          handler->processCanFrame(frame);
          return;
        }
      }
    });

    const size_t n = info.joints.size();
    if (n == 0) throw std::invalid_argument("no joints defined for VescSystemHardwareInterface");
    handlers_.reserve(n);
    hw_positions_.assign(n, 0.0);
    hw_velocities_.assign(n, 0.0);
    hw_efforts_.assign(n, 0.0);
    hw_duties_.assign(n, 0.0);
    cmd_velocities_.assign(n, 0.0);
    last_nonzero_cmd_time_.assign(n, std::nullopt);
    regulators_.assign(mode == ControlMode::SPEED ? n : 0, WheelSpeedRegulator(regulator));
    saturated_for_s_.assign(regulators_.size(), 0.0);
    since_report_s_.assign(regulators_.size(), kSaturationReportEvery);
    reported_dips_.assign(mode != ControlMode::RPM && speed_dip_hold > 0.0 ? n : 0, 0);
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      status_age_s_.assign(n, std::numeric_limits<double>::quiet_NaN());
      status_fail_stop_ = false;
    }
    position_interfaces_.clear();
    velocity_interfaces_.clear();
    effort_interfaces_.clear();
    command_interfaces_.clear();

    for (const auto& joint : info.joints) {
      const Params& jp = joint.parameters;
      const std::string jscope = "joint " + joint.name;
      warnIgnored(jp, jscope, {"min_erpm", "wheel_radius"});

      position_interfaces_.push_back(joint.name + "/" + hardware_interface::HW_IF_POSITION);
      velocity_interfaces_.push_back(joint.name + "/" + hardware_interface::HW_IF_VELOCITY);
      effort_interfaces_.push_back(joint.name + "/" + hardware_interface::HW_IF_EFFORT);
      command_interfaces_.push_back(joint.name + "/" + hardware_interface::HW_IF_VELOCITY);

      const int can_id = toInt(require(jp, "can_id", jscope), "can_id", jscope);
      if (can_id < 0 || can_id > 254) fail(jscope, "can_id", "must be in [0, 254]");

      const int poles = toInt(require(jp, "poles", jscope), "poles", jscope);
      if (poles < 2) fail(jscope, "poles", "must be >= 2");

      auto handler = std::make_unique<VescHandler>(static_cast<uint8_t>(can_id), joint.name, poles);
      handler->setSendFrameFunc([this](const can_frame& frame) { return can_->sendFrame(frame); });
      handler->setControlMode(mode);
      handler->setGearRatio(gear_ratio);
      handler->setMinDuty(min_duty);
      handler->setSpeedDipHold(speed_dip_hold);

      if (mode != ControlMode::RPM) {
        // В режимах duty и speed скорость задаётся через калибровку: duty = motor_rps / max_rps (в speed это
        // прямая связь, остальное добирает регулятор).
        handler->setMaxRps(positiveDouble(jp, "max_rps", jscope, std::numeric_limits<double>::quiet_NaN()));
      } else if (jp.count("max_rps") != 0) {
        RCLCPP_INFO(logger(), "%s: max_rps is not used in rpm mode", jscope.c_str());
      }

      RCLCPP_INFO(logger(), "%s: can_id=%d poles=%d (pole_pairs=%d) max_rps=%.2f", jscope.c_str(), can_id, poles,
                  handler->getPolePairs(), handler->getMaxRps());
      handlers_.push_back(std::move(handler));
    }

    // Имена колёс в сводке: имя joint без «_wheel_joint» / «_joint» (left_front_wheel_joint → left_front).
    std::vector<std::string> labels;
    for (const auto& joint : info.joints) {
      std::string label = joint.name;
      for (const std::string suffix : {"_wheel_joint", "_joint"}) {
        if (label.size() > suffix.size() && label.compare(label.size() - suffix.size(), suffix.size(), suffix) == 0) {
          label.erase(label.size() - suffix.size());
          break;
        }
      }
      labels.push_back(label);
    }
    telemetry_ = std::make_unique<WheelTelemetry>(labels, telemetry_period);
    if (telemetry_->enabled()) {
      RCLCPP_INFO(logger(), "wheel_telemetry line every %.0f s of motion (0 = off: telemetry_log_period)",
                  telemetry_period);
    }
  } catch (const std::exception& e) {
    RCLCPP_FATAL(logger(), "Invalid ros2_control configuration: %s", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn VescSystemHardwareInterface::on_configure(const rclcpp_lifecycle::State&) {
  if (!can_->open()) {
    RCLCPP_FATAL(logger(), "Failed to open CAN interface %s", can_->name().c_str());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn VescSystemHardwareInterface::on_cleanup(const rclcpp_lifecycle::State&) {
  can_->close();
  return CallbackReturn::SUCCESS;
}

CallbackReturn VescSystemHardwareInterface::on_activate(const rclcpp_lifecycle::State&) {
  std::fill(cmd_velocities_.begin(), cmd_velocities_.end(), 0.0);
  for (const auto& name : command_interfaces_) set_command(name, 0.0);
  std::fill(last_nonzero_cmd_time_.begin(), last_nonzero_cmd_time_.end(), std::nullopt);
  for (auto& regulator : regulators_) regulator.reset();
  std::fill(saturated_for_s_.begin(), saturated_for_s_.end(), 0.0);
  if (telemetry_) telemetry_->reset();
  motors_relaxed_ = false;
  // Возраст статусов считается не раньше активации: VESC, который ещё не успел прислать STATUS, получает
  // status_timeout на первый пакет, а не стоп с первого же цикла.
  activated_at_ = std::chrono::steady_clock::now();
  all_fresh_since_.reset();
  fail_stop_ = false;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    std::fill(status_age_s_.begin(), status_age_s_.end(), 0.0);
    status_fail_stop_ = false;
  }
  RCLCPP_INFO(logger(), "Activated: %zu VESC on %s", handlers_.size(), can_->name().c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn VescSystemHardwareInterface::on_deactivate(const rclcpp_lifecycle::State&) {
  stopAllMotors();
  std::lock_guard<std::mutex> lock(status_mutex_);
  std::fill(status_age_s_.begin(), status_age_s_.end(), std::numeric_limits<double>::quiet_NaN());
  status_fail_stop_ = false;
  return CallbackReturn::SUCCESS;
}

CallbackReturn VescSystemHardwareInterface::on_shutdown(const rclcpp_lifecycle::State&) {
  if (can_ && can_->isOpen()) {
    stopAllMotors();
    can_->close();
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn VescSystemHardwareInterface::on_error(const rclcpp_lifecycle::State&) {
  RCLCPP_ERROR(logger(), "Entering error state, closing CAN");
  if (can_) can_->close();
  return CallbackReturn::SUCCESS;
}

void VescSystemHardwareInterface::stopAllMotors() {
  for (auto& handler : handlers_) handler->sendVelocity(0.0);
}

bool VescSystemHardwareInterface::commandedRecently(std::size_t i, const rclcpp::Time& now) const {
  const auto& last = last_nonzero_cmd_time_[i];
  // rclcpp::Time бросает std::runtime_error при вычитании времени других часов (так и упал первый write() на Lyrical:
  // «can't subtract times with different time sources [3 != 1]» — менеджер шлёт steady, а здесь было ROS-время).
  // Время команды берётся из того же write(), так что типы совпадают; сменились часы менеджера — команда устарела.
  if (!last || last->get_clock_type() != now.get_clock_type()) return false;
  return (now - *last).seconds() < command_timeout_;
}

std::unique_ptr<CanInterface> VescSystemHardwareInterface::makeCanInterface(const std::string& name) {
  return std::make_unique<CanInterface>(name);
}

// ─── Интерфейсы ─────────────────────────────────────────────────────────────

// Набор интерфейсов тот же, что у прежней версии: на каждый joint position, velocity, effort (состояние)
// и velocity (команда), плюс battery/voltage. Объявленные в URDF создаёт ros2_control, остальные — здесь.
// battery/battery_voltage — то же напряжение для режима batteries у battery_state_broadcaster 6.x.
std::vector<hardware_interface::InterfaceDescription>
VescSystemHardwareInterface::export_unlisted_state_interface_descriptions() {
  std::vector<hardware_interface::InterfaceDescription> unlisted;
  for (const auto& joint : get_hardware_info().joints) {
    for (const char* name :
         {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, hardware_interface::HW_IF_EFFORT}) {
      if (!declares(joint.state_interfaces, name)) unlisted.emplace_back(joint.name, doubleInterface(name));
    }
  }
  unlisted.emplace_back("battery", doubleInterface("voltage"));
  unlisted.emplace_back("battery", doubleInterface("battery_voltage"));
  return unlisted;
}

std::vector<hardware_interface::InterfaceDescription>
VescSystemHardwareInterface::export_unlisted_command_interface_descriptions() {
  std::vector<hardware_interface::InterfaceDescription> unlisted;
  for (const auto& joint : get_hardware_info().joints) {
    if (!declares(joint.command_interfaces, hardware_interface::HW_IF_VELOCITY)) {
      unlisted.emplace_back(joint.name, doubleInterface(hardware_interface::HW_IF_VELOCITY));
    }
  }
  return unlisted;
}

// ─── Цикл управления ────────────────────────────────────────────────────────

return_type VescSystemHardwareInterface::read(const rclcpp::Time&, const rclcpp::Duration&) {
  double min_voltage = std::numeric_limits<double>::infinity();

  for (size_t i = 0; i < handlers_.size(); ++i) {
    const auto& handler = handlers_[i];
    hw_velocities_[i] = finite_or(handler->getVelocityRadPerSec());
    hw_positions_[i] = finite_or(handler->getAccumulatedPosition());

    const auto state = handler->getLastState();
    hw_efforts_[i] = finite_or(state.current_motor);
    hw_duties_[i] = finite_or(state.duty_cycle);
    if (std::isfinite(state.voltage_input) && state.voltage_input > 0.0) {
      min_voltage = std::min(min_voltage, state.voltage_input);
    }
  }

  // Нули — это VESC, которые ещё не прислали STATUS_5; пока никто не прислал, держим прошлое значение.
  if (std::isfinite(min_voltage)) hw_battery_voltage_ = min_voltage;

  for (size_t i = 0; i < handlers_.size(); ++i) {
    set_state(position_interfaces_[i], hw_positions_[i]);
    set_state(velocity_interfaces_[i], hw_velocities_[i]);
    set_state(effort_interfaces_[i], hw_efforts_[i]);
  }
  set_state(battery_voltage_interface_, hw_battery_voltage_);
  set_state(battery_state_voltage_interface_, hw_battery_voltage_);
  return return_type::OK;
}

return_type VescSystemHardwareInterface::write(const rclcpp::Time& time, const rclcpp::Duration& period) {
  bool all_idle = true;
  const double dt = period.seconds();
  // Статусы молчат — ноль всем колёсам: дальше та же логика, что у нулевой команды (явные нули до таймаута команд,
  // потом тишина). Не return_type::ERROR: в ros2_control 6 компонент ушёл бы в ERROR до ручного перезапуска.
  const bool stopped = watchStatuses(std::chrono::steady_clock::now());

  for (size_t i = 0; i < handlers_.size(); ++i) {
    double& cmd = cmd_velocities_[i];
    cmd = get_command(command_interfaces_[i]);
    if (!std::isfinite(cmd)) {
      RCLCPP_ERROR_ONCE(logger(), "[%s] non-finite velocity command, treating as zero",
                        handlers_[i]->getLabel().c_str());
      cmd = 0.0;
      set_command(command_interfaces_[i], 0.0);
    }
    if (stopped) cmd = 0.0;

    const bool regulated = control_mode_ == ControlMode::SPEED;
    if (std::abs(cmd) > kZeroVelocityThreshold) {
      last_nonzero_cmd_time_[i] = time;
      if (regulated) {
        handlers_[i]->sendDuty(regulatedDuty(i, cmd, dt));
      } else {
        handlers_[i]->sendVelocity(cmd);
      }
      all_idle = false;
    } else {
      // Нулевая команда (и стоп сторожа статусов): регулятор забывает поправку — на стоящем роботе она не копится,
      // следующий старт идёт от одной калибровки.
      if (regulated) {
        regulators_[i].reset();
        saturated_for_s_[i] = 0.0;
      }
      if (commandedRecently(i, time)) {
        // Недавно двигались: шлём явный ноль, чтобы VESC тормозил, а не ждал своего таймаута.
        handlers_[i]->sendVelocity(0.0);
        all_idle = false;
      }
      // Иначе таймаут истёк: ничего не отправляем, VESC по своему таймауту отпускает мотор.
    }
  }

  recordTelemetry(dt);

  if (all_idle != motors_relaxed_) {
    motors_relaxed_ = all_idle;
    if (motors_relaxed_) {
      RCLCPP_INFO(logger(), "All motors relaxed after %.2fs without commands", command_timeout_);
    } else {
      RCLCPP_INFO(logger(), "Motors active (%.2fs command timeout armed)", command_timeout_);
    }
  }
  return return_type::OK;
}

void VescSystemHardwareInterface::recordTelemetry(double dt) {
  if (!telemetry_ || !telemetry_->enabled()) return;
  for (std::size_t i = 0; i < handlers_.size(); ++i) {
    const double cmd = cmd_velocities_[i];
    const double speed = hw_velocities_[i];
    const bool moving = std::abs(cmd) > kZeroVelocityThreshold || std::abs(speed) > kTelemetryMovingSpeed;
    double correction = std::numeric_limits<double>::quiet_NaN();
    bool saturated = false;
    if (i < regulators_.size()) {
      correction = regulators_[i].integral() * (cmd < 0.0 ? -1.0 : 1.0);  // «+» — регулятор добавляет ход
      saturated = regulators_[i].saturated();
    }
    telemetry_->add(i, dt, speed, hw_efforts_[i], hw_duties_[i], correction, saturated, moving);
    if (i < reported_dips_.size()) {
      const std::uint64_t dips = handlers_[i]->speedDips();
      telemetry_->addDips(i, dips - reported_dips_[i]);
      reported_dips_[i] = dips;
    }
  }
  telemetry_->addBattery(hw_battery_voltage_);
  if (const auto line = telemetry_->tick(dt)) RCLCPP_INFO(logger(), "%s", line->c_str());
}

double VescSystemHardwareInterface::speedAtFullDuty(std::size_t i) const {
  double scale = 1.0;
  if (max_rps_voltage_ > 0.0 && hw_battery_voltage_ > 0.0) {
    scale = std::clamp(hw_battery_voltage_ / max_rps_voltage_, kMinVoltageScale, kMaxVoltageScale);
  }
  return handlers_[i]->wheelSpeedAtFullDuty() * scale;
}

double VescSystemHardwareInterface::regulatedDuty(std::size_t i, double cmd, double dt) {
  // Скорость — прямо из обработчика: STATUS мог прийти уже после read() этого цикла.
  const double measured = handlers_[i]->getVelocityRadPerSec();
  // Ложный провал eRPM (#6750): прежняя скорость годится наружу, но мерить по ней ошибку нельзя — регулятор считает,
  // что замера нет, и держит набранную поправку.
  const double feedback = handlers_[i]->speedHeld() ? std::numeric_limits<double>::quiet_NaN() : measured;
  const double duty = regulators_[i].update(cmd, feedback, speedAtFullDuty(i), dt);

  const double step = std::isfinite(dt) && dt > 0.0 ? dt : 0.0;
  since_report_s_[i] = std::min(since_report_s_[i] + step, kSaturationReportEvery);
  saturated_for_s_[i] = regulators_[i].saturated() ? saturated_for_s_[i] + step : 0.0;
  if (saturated_for_s_[i] >= kSaturationReportAfter && since_report_s_[i] >= kSaturationReportEvery) {
    since_report_s_[i] = 0.0;
    RCLCPP_WARN(logger(),
                "[%s] speed regulator at its limit (+%.3f duty) for %.1f s: wheel at %.2f of %.2f rad/s commanded "
                "(stiff or blocked wheel, overload, or max_rps too high)",
                handlers_[i]->getLabel().c_str(), std::abs(regulators_[i].integral()), saturated_for_s_[i], measured,
                cmd);
  }
  return duty;
}

bool VescSystemHardwareInterface::watchStatuses(SteadyTime now) {
  std::size_t worst = handlers_.size();
  double worst_age = 0.0;
  std::unique_lock<std::mutex> lock(status_mutex_, std::try_to_lock);  // цикл не ждёт таймер публикации
  for (std::size_t i = 0; i < handlers_.size(); ++i) {
    const auto last = handlers_[i]->lastStatusTime();
    const SteadyTime since = (last && *last > activated_at_) ? *last : activated_at_;
    const double age = std::chrono::duration<double>(now - since).count();
    if (lock.owns_lock() && i < status_age_s_.size()) status_age_s_[i] = age;
    if (age > status_timeout_ && age > worst_age) {
      worst = i;
      worst_age = age;
    }
  }

  if (worst < handlers_.size()) {
    all_fresh_since_.reset();
    if (!fail_stop_) {
      fail_stop_ = true;
      RCLCPP_ERROR(logger(),
                   "No status from VESC %s (CAN id %d) for %.0f ms > %.0f ms: zero to every wheel until all VESC "
                   "report for %.1f s",
                   handlers_[worst]->getLabel().c_str(), handlers_[worst]->getCanId(), worst_age * 1000.0,
                   status_timeout_ * 1000.0, status_recovery_);
    }
  } else if (fail_stop_) {
    if (!all_fresh_since_) all_fresh_since_ = now;
    if (std::chrono::duration<double>(now - *all_fresh_since_).count() >= status_recovery_) {
      fail_stop_ = false;
      all_fresh_since_.reset();
      RCLCPP_WARN(logger(), "All VESC statuses are back for %.1f s: wheel commands resume", status_recovery_);
    }
  }
  if (lock.owns_lock()) status_fail_stop_ = fail_stop_;
  return fail_stop_;
}

// ─── HardwareStatus (#6619) ─────────────────────────────────────────────────

CallbackReturn VescSystemHardwareInterface::init_hardware_status_message(
    control_msgs::msg::HardwareStatus& msg_template) {
  const auto& info = get_hardware_info();
  msg_template.hardware_id = info.name;
  msg_template.hardware_device_states.resize(info.joints.size());
  for (std::size_t i = 0; i < info.joints.size(); ++i) {
    const auto& joint = info.joints[i];
    auto& device = msg_template.hardware_device_states[i];
    device.device_id = joint.name;
    device.hardware_status.resize(1);
    auto& generic = device.hardware_status[0];
    generic.manufacturer = "VESC";
    const auto can_id = joint.parameters.find("can_id");
    generic.model = "CAN id " + (can_id == joint.parameters.end() ? std::string("?") : can_id->second);
    generic.state_details.resize(2);
    generic.state_details[0].key = "status_age_ms";
    generic.state_details[1].key = "fail_stop";
  }
  return CallbackReturn::SUCCESS;
}

return_type VescSystemHardwareInterface::update_hardware_status_message(control_msgs::msg::HardwareStatus& msg) {
  using control_msgs::msg::GenericHardwareState;
  std::lock_guard<std::mutex> lock(status_mutex_);
  const std::size_t n = std::min(msg.hardware_device_states.size(), status_age_s_.size());
  for (std::size_t i = 0; i < n; ++i) {
    auto& states = msg.hardware_device_states[i].hardware_status;
    if (states.empty() || states[0].state_details.size() < 2) continue;
    auto& generic = states[0];
    const double age = status_age_s_[i];
    char age_text[32];
    if (std::isnan(age)) {
      // Компонент не активен: возраста нет, судить не о чем.
      generic.health_status = GenericHardwareState::HEALTH_UNKNOWN;
      generic.connectivity_status = GenericHardwareState::CONNECT_UNKNOWN;
      generic.error_domain.clear();
      std::snprintf(age_text, sizeof(age_text), "nan");
    } else {
      const bool silent = age > status_timeout_;
      generic.health_status = silent ? GenericHardwareState::HEALTH_ERROR : GenericHardwareState::HEALTH_OK;
      generic.connectivity_status = silent ? GenericHardwareState::CONNECT_DOWN : GenericHardwareState::CONNECT_UP;
      if (silent) {
        generic.error_domain.assign(1, GenericHardwareState::ERROR_HW);
      } else {
        generic.error_domain.clear();
      }
      std::snprintf(age_text, sizeof(age_text), "%.0f", age * 1000.0);
    }
    generic.state_details[0].value = age_text;
    generic.state_details[1].value = status_fail_stop_ ? "true" : "false";
  }
  return return_type::OK;
}

}  // namespace vesc_nexus

PLUGINLIB_EXPORT_CLASS(vesc_nexus::VescSystemHardwareInterface, hardware_interface::SystemInterface)
