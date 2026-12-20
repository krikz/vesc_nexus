// ros2_control SystemInterface для привода на VESC по CAN.
#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "vesc_nexus/can_interface.hpp"
#include "vesc_nexus/vesc_handler.hpp"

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
  // (effort, battery/voltage и, на всякий случай, position/velocity), драйвер добавляет как «unlisted».
  std::vector<hardware_interface::InterfaceDescription> export_unlisted_state_interface_descriptions() override;
  std::vector<hardware_interface::InterfaceDescription> export_unlisted_command_interface_descriptions() override;

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  /// Имя интерфейса напряжения батареи (минимум по VESC, В).
  static constexpr const char* kBatteryVoltageInterface = "battery/voltage";

protected:
  /// Создать интерфейс шины по имени из URDF (параметр can_interface). Тест цикла подменяет шину,
  /// чтобы гонять configure → activate → read()/write() без SocketCAN и железа.
  virtual std::unique_ptr<CanInterface> makeCanInterface(const std::string& name);

private:
  void stopAllMotors();
  /// Команда на joint i была ненулевой меньше command_timeout_ назад по часам write().
  bool commandedRecently(std::size_t i, const rclcpp::Time& now) const;

  std::unique_ptr<CanInterface> can_;
  std::vector<std::unique_ptr<VescHandler>> handlers_;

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
  std::vector<double> cmd_velocities_;  // рад/с
  double hw_battery_voltage_{0.0};      // минимальное ненулевое напряжение среди VESC, В

  // Таймаут команд: после command_timeout_ секунд нулевых команд фреймы не отправляются, мотор расслабляется.
  // Время берётся только из аргумента write(): тип часов задаёт controller_manager (Humble — ROS-время, ros2_control 6
  // в Lyrical — steady). Пусто — ненулевой команды ещё не было.
  std::vector<std::optional<rclcpp::Time>> last_nonzero_cmd_time_;
  double command_timeout_{0.5};
  bool motors_relaxed_{false};
};

}  // namespace vesc_nexus
