// ros2_control SystemInterface для привода на VESC по CAN.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <control_msgs/msg/hardware_status.hpp>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "vesc_nexus/can_interface.hpp"
#include "vesc_nexus/vesc_handler.hpp"
#include "vesc_nexus/wheel_speed_regulator.hpp"
#include "vesc_nexus/wheel_telemetry.hpp"

namespace vesc_nexus {

class VescSystemHardwareInterface : public hardware_interface::SystemInterface {
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(VescSystemHardwareInterface)

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state) override;

  // ros2_control 6 (Lyrical): интерфейсы из URDF ros2_control создаёт и хранит сам; то, чего в URDF нет
  // (effort, battery/voltage, battery/battery_voltage и, на всякий случай, position/velocity), драйвер добавляет
  // как «unlisted».
  std::vector<hardware_interface::InterfaceDescription> export_unlisted_state_interface_descriptions() override;
  std::vector<hardware_interface::InterfaceDescription> export_unlisted_command_interface_descriptions() override;

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  // Состояние VESC в control_msgs/HardwareStatus (ros2_control 6): по устройству на joint — здоровье, связь, возраст
  // статусов. Публикует ros2_control в ~/hardware_status, если у <hardware> задан status_publish_rate (#6619).
  // ros2_control зовёт init_* до on_init(): шаблон строится по HardwareInfo, а не по обработчикам VESC.
  hardware_interface::CallbackReturn init_hardware_status_message(
    control_msgs::msg::HardwareStatus& msg_template) override;
  hardware_interface::return_type update_hardware_status_message(control_msgs::msg::HardwareStatus& msg) override;

  /// Статусы какого-то VESC молчат дольше status_timeout: write() шлёт ноль всем колёсам (#6619).
  bool statusFailStop() const { return fail_stop_; }

  /// Режим speed: регулятор колеса i упёрся в потолок поправки (колесо не выходит на команду).
  bool speedRegulatorSaturated(std::size_t i) const { return i < regulators_.size() && regulators_[i].saturated(); }

  /// Приоритет SCHED_FIFO потока приёма CAN по умолчанию: ниже цикла controller_manager (50).
  static constexpr int kDefaultCanRxPriority = 49;

  /// Имя интерфейса напряжения батареи (минимум по VESC, В): режим sensor_name у battery_state_broadcaster.
  static constexpr const char* kBatteryVoltageInterface = "battery/voltage";
  /// То же напряжение под именем режима batteries у battery_state_broadcaster 6.x (Lyrical): он читает
  /// <батарея>/battery_voltage. Режим sensor_name в 6.11 из YAML не настроить (krikz/rob_box_project#6302).
  static constexpr const char* kBatteryStateVoltageInterface = "battery/battery_voltage";

protected:
  /// Создать интерфейс шины по имени из URDF (параметр can_interface). Тест цикла подменяет шину,
  /// чтобы гонять configure → activate → read()/write() без SocketCAN и железа.
  virtual std::unique_ptr<CanInterface> makeCanInterface(const std::string& name);

private:
  using SteadyTime = std::chrono::steady_clock::time_point;

  void stopAllMotors();
  /// Команда на joint i была ненулевой меньше command_timeout_ назад по часам write().
  bool commandedRecently(std::size_t i, const rclcpp::Time& now) const;
  /// Сторож статусов (#6619): возраст STATUS каждого VESC на now (от активации, если статуса после неё не было),
  /// вход в «стоп» и выход из него. true — сейчас стоп: все колёса получают ноль.
  bool watchStatuses(SteadyTime now);
  /// Режим speed: скорость колеса i при duty 1 на нынешнем напряжении батареи, рад/с. Калибровка max_rps снята при
  /// max_rps_voltage; без этого параметра или пока напряжение неизвестно — как при калибровке.
  double speedAtFullDuty(std::size_t i) const;
  /// Режим speed: duty колеса i от регулятора; заодно строка в журнал, если колесо долго не выходит на команду.
  double regulatedDuty(std::size_t i, double cmd, double dt);

  std::unique_ptr<CanInterface> can_;
  std::vector<std::unique_ptr<VescHandler>> handlers_;

  // Режим speed (krikz/rob_box_project#6733): по регулятору на колесо. Скорость меряет eRPM из STATUS, duty —
  // прямая связь по max_rps (с поправкой на напряжение батареи) плюс ограниченная поправка ПИ.
  ControlMode control_mode_{ControlMode::DUTY};
  std::vector<WheelSpeedRegulator> regulators_;
  double max_rps_voltage_{0.0};            // В, при котором снят max_rps; 0 — без поправки на напряжение
  std::vector<double> saturated_for_s_;    // сколько подряд регулятор колеса у потолка
  std::vector<double> since_report_s_;     // сколько прошло с прошлой строки об этом в журнале

  // Сводка колёс в журнал раз в telemetry_log_period секунд хода (krikz/rob_box_project#4283): строка logfmt
  // «wheel_telemetry …» → Loki. Стоящий робот журнал не пишет.
  std::unique_ptr<WheelTelemetry> telemetry_;
  void recordTelemetry(double dt);
  // Ложные провалы eRPM (krikz/rob_box_project#6750): скорость в провале — прежняя (VescHandler), регулятору — «замера
  // нет». Здесь — сколько провалов каждого колеса уже попало в сводку; пусто — фильтр выключен.
  std::vector<std::uint64_t> reported_dips_;

  // Полные имена интерфейсов по joint ("<joint>/position" и т. д.): готовятся в on_init, в цикле строки не собираются.
  std::vector<std::string> position_interfaces_;
  std::vector<std::string> velocity_interfaces_;
  std::vector<std::string> effort_interfaces_;
  std::vector<std::string> command_interfaces_;

  // Значения по joint. В интерфейсы ros2_control они попадают через set_state() в read(),
  // команды забираются get_command() в write(). Размер после on_init не меняется.
  std::vector<double> hw_positions_;    // рад
  std::vector<double> hw_velocities_;   // рад/с
  std::vector<double> hw_efforts_;      // ток мотора, А
  std::vector<double> hw_duties_;       // duty из STATUS (что VESC делает сейчас), для сводки в журнал
  std::vector<double> cmd_velocities_;  // рад/с
  double hw_battery_voltage_{0.0};      // минимальное ненулевое напряжение среди VESC, В
  // Имена интерфейсов батареи — строками заранее: «battery/battery_voltage» длиннее короткой строки std::string,
  // сборка в read() выделяла бы память в цикле управления.
  const std::string battery_voltage_interface_{kBatteryVoltageInterface};
  const std::string battery_state_voltage_interface_{kBatteryStateVoltageInterface};

  // Таймаут команд: после command_timeout_ секунд нулевых команд фреймы не отправляются, мотор расслабляется.
  // Время берётся только из аргумента write(): тип часов задаёт controller_manager (Humble — ROS-время, ros2_control 6
  // в Lyrical — steady). Пусто — ненулевой команды ещё не было.
  std::vector<std::optional<rclcpp::Time>> last_nonzero_cmd_time_;
  double command_timeout_{0.5};
  bool motors_relaxed_{false};

  // Сторож статусов (#6619). VESC шлют STATUS ~50 Гц; нет статуса дольше status_timeout_ у любого — ноль всем колёсам,
  // назад — после status_recovery_ ровных статусов у всех. Часы — steady, как у приёма CAN в VescHandler.
  double status_timeout_{0.1};
  double status_recovery_{0.5};
  SteadyTime activated_at_{};
  std::optional<SteadyTime> all_fresh_since_;
  bool fail_stop_{false};

  // Снимок для HardwareStatus: write() обновляет без ожидания (try_lock), таймер публикации ros2_control читает.
  mutable std::mutex status_mutex_;
  std::vector<double> status_age_s_;  // по joint; NaN — компонент не активен, возраста нет
  bool status_fail_stop_{false};
};

}  // namespace vesc_nexus
