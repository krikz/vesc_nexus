// Один VESC: преобразование скорости колеса в CAN-команду и разбор телеметрии.
#pragma once

#include <linux/can.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>

#include <vesc_msgs/msg/vesc_state.hpp>

#include "vesc_nexus/speed_dip_filter.hpp"

namespace vesc_nexus {

enum class ControlMode {
  DUTY,   ///< Открытый контур: duty cycle. Скорость задаётся через калибровку max_rps.
  RPM,    ///< Замкнутый контур: целевой ERPM, скорость держит PID внутри VESC.
  SPEED   ///< Замкнутый контур в драйвере: duty по калибровке max_rps плюс поправка регулятора по eRPM
          ///< (WheelSpeedRegulator в VescSystemHardwareInterface); min_duty не применяется.
};

/// processCanFrame() вызывается из потока приёма CAN, остальные методы — из потока controller_manager.
class VescHandler {
public:
  using SendFrameFunc = std::function<bool(const can_frame&)>;

  /// @param can_id  VESC ID на шине (0..254).
  /// @param label   Имя joint, используется в логах.
  /// @param poles   Число полюсов мотора; pole_pairs = max(1, poles / 2).
  VescHandler(uint8_t can_id, std::string label, int poles);

  void setSendFrameFunc(SendFrameFunc func);
  void setControlMode(ControlMode mode) { control_mode_ = mode; }

  /// Передаточное число редуктора: wheel_rps = motor_rps / gear_ratio. Невалидное значение игнорируется.
  void setGearRatio(double gear_ratio);
  /// Обороты мотора в секунду при duty = 100 % (режимы DUTY и SPEED). Невалидное значение игнорируется.
  void setMaxRps(double max_rps);
  /// Минимальный duty для преодоления мёртвой зоны, 0..1 (только режим DUTY). Невалидное значение игнорируется.
  void setMinDuty(double min_duty);
  /// Сколько держать прежнюю скорость, когда eRPM в STATUS ложно провалился (SpeedDipFilter), с; 0 — верить каждому
  /// замеру. Работает в режимах DUTY и SPEED: в RPM команда — обороты, о duty драйвер не знает. Невалидное
  /// значение игнорируется. Вызывать до приёма кадров.
  void setSpeedDipHold(double seconds);

  /// Разобрать входящий фрейм. Фреймы других VESC, 11-битные ID и неизвестные пакеты игнорируются.
  void processCanFrame(const can_frame& frame);

  /// Отправить скорость колеса (рад/с) в текущем режиме. NaN/Inf не отправляется, возвращает false.
  /// В режиме SPEED это duty по одной калибровке, без min_duty и без поправки: регулятор живёт в интерфейсе
  /// и шлёт свой duty через sendDuty(); отсюда в этом режиме уходит только ноль (стоп).
  bool sendVelocity(double wheel_rad_s);
  /// Отправить duty как есть, [-1, 1] (режим SPEED: duty посчитал регулятор). NaN/Inf не отправляется.
  bool sendDuty(double duty);
  /// Скорость колеса при duty = 100 % по калибровке max_rps, рад/с (с учётом gear_ratio).
  double wheelSpeedAtFullDuty() const;

  uint8_t getCanId() const { return can_id_; }
  const std::string& getLabel() const { return label_; }
  int getPolePairs() const { return pole_pairs_; }
  ControlMode getControlMode() const { return control_mode_; }
  double getGearRatio() const { return gear_ratio_; }
  double getMaxRps() const { return max_rps_; }
  double getMinDuty() const { return min_duty_; }

  /// Снимок телеметрии (потокобезопасно). erpm — как пришёл в STATUS; speed_rpm — механические обороты вала мотора,
  /// в ложном провале eRPM — прежние.
  vesc_msgs::msg::VescState getLastState() const;
  /// Угловая скорость колеса, рад/с (с учётом gear_ratio); в ложном провале eRPM — прежняя (setSpeedDipHold).
  double getVelocityRadPerSec() const;
  /// Последний STATUS — ложный провал eRPM: скорость сейчас прежняя, а не измеренная.
  bool speedHeld() const;
  /// Сколько ложных провалов eRPM было с создания.
  std::uint64_t speedDips() const;
  /// Накопленный угол колеса, рад: интеграл скорости по реальным интервалам между STATUS-пакетами.
  double getAccumulatedPosition() const;
  /// Когда пришёл последний статусный пакет этого VESC — любой из STATUS 1/2/4/5, по steady-часам потока приёма;
  /// пусто — ещё ни одного (#6619). Жив VESC по любому своему статусу: потеря отдельных кадров STATUS_1 на шине
  /// (MCP2515 переполняется на ~0,03 % кадров) не выглядит молчанием (krikz/rob_box_project#6714).
  std::optional<std::chrono::steady_clock::time_point> lastStatusTime() const;

private:
  /// Обороты мотора в секунду для заданной скорости колеса.
  double motorRpsFor(double wheel_rad_s) const;
  double dutyFor(double wheel_rad_s) const;
  double erpmFor(double wheel_rad_s) const;
  /// Обновить скорость и позицию после CAN_PACKET_STATUS. Вызывать под state_mutex_.
  void updateMotion();

  const uint8_t can_id_;
  const std::string label_;
  const int pole_pairs_;

  SendFrameFunc send_frame_;
  ControlMode control_mode_{ControlMode::DUTY};
  double gear_ratio_{1.0};
  double max_rps_{15.0};
  double min_duty_{0.0};
  /// duty, который VESC исполняет: последний отправленный; в режиме RPM — 0. Пишет цикл, читает поток приёма CAN.
  std::atomic<double> commanded_duty_{0.0};

  mutable std::mutex state_mutex_;
  SpeedDipFilter dip_filter_;
  vesc_msgs::msg::VescState state_;
  double velocity_rad_s_{0.0};
  double position_rad_{0.0};
  bool have_status_{false};
  std::chrono::steady_clock::time_point last_status_time_;  // STATUS_1: интеграл позиции
  bool have_any_status_{false};
  std::chrono::steady_clock::time_point last_any_status_time_;  // любой STATUS: сторож статусов
};

}  // namespace vesc_nexus
