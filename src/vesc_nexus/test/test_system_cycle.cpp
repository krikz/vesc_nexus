// Цикл ros2_control для VescSystemHardwareInterface на собранном ResourceManager — без SocketCAN и железа.
//
// Шина подменена (FakeCan): кадры, которые драйвер отправляет, записываются, телеметрию VESC тест подаёт сам.
// Проверяется то, что раньше видели только на роботе: configure → activate, сотни циклов read()/write() без
// исключений из set_state()/get_command(), команда скорости → кадр SET_DUTY с тем же duty, что у одиночного
// VescHandler, телеметрия → состояния joint и battery/voltage, NaN → явный ноль, тишина после таймаута команд,
// стоп при деактивации. Параметры — как у робота (rob_box_ros2_control.xacro, sim:=false).
//
// Живые VESC шлют STATUS ~50 Гц: каждый цикл стенда повторяет последний STATUS каждого «живого» VESC. Сторож
// статусов (#6619): VESC замолчал дольше status_timeout (0,1 с) — ноль всем колёсам и HardwareStatus ERROR у него,
// назад — после status_recovery (0,5 с) ровных статусов у всех; VESC, не приславший ни одного STATUS, получает
// status_timeout от активации.
#include <gtest/gtest.h>

#include <linux/can.h>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <control_msgs/msg/generic_hardware_state.hpp>
#include <control_msgs/msg/hardware_status.hpp>
#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <hardware_interface/resource_manager.hpp>
#include <hardware_interface/types/hardware_component_params.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <hardware_interface/types/lifecycle_state_names.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <rcutils/logging.h>

#include "vesc_nexus/can_interface.hpp"
#include "vesc_nexus/message_translator.hpp"
#include "vesc_nexus/vesc_handler.hpp"
#include "vesc_nexus/vesc_system_hardware_interface.hpp"
#include "vesc_nexus/wheel_speed_regulator.hpp"

namespace {

using hardware_interface::return_type;

constexpr char kComponent[] = "VescSystem";
constexpr double kGearRatio = 2.87742;
constexpr double kMinDuty = 0.05;
constexpr double kMaxRps = 16.1772;
constexpr int kPoles = 30;
constexpr double kCommandTimeout = 0.2;  // с; у робота 0.5 (по умолчанию), здесь короче, чтобы тест шёл быстро
constexpr int kCycles = 250;             // 5 с работы на 50 Гц
constexpr double kStatusTimeout = 0.1;   // с, умолчание драйвера (#6619)
constexpr double kStatusRecovery = 0.5;  // с, умолчание драйвера (#6619)

// joint → VESC ID на шине, как в rob_box_ros2_control.xacro.
const std::map<std::string, uint8_t> kJoints = {
  {"left_front_wheel_joint", 49},
  {"right_front_wheel_joint", 94},
  {"left_rear_wheel_joint", 81},
  {"right_rear_wheel_joint", 124},
};

std::string jointXml(const std::string& name, uint8_t can_id) {
  return "<joint name=\"" + name + "\">"
         "<command_interface name=\"velocity\"><param name=\"min\">-10</param><param name=\"max\">10</param>"
         "</command_interface>"
         "<state_interface name=\"velocity\"/><state_interface name=\"position\"/>"
         "<param name=\"can_id\">" + std::to_string(can_id) + "</param>"
         "<param name=\"poles\">" + std::to_string(kPoles) + "</param>"
         "<param name=\"max_rps\">16.1772</param>"
         "</joint>";
}

std::string robotUrdf(const std::string& extra_hardware_params = "", const std::string& control_mode = "duty") {
  std::string urdf =
    "<?xml version=\"1.0\"?><robot name=\"vesc_cycle_test\"><link name=\"base_link\"/>";
  for (const auto& [joint, can_id] : kJoints) {
    (void)can_id;
    urdf += "<link name=\"" + joint + "_link\"/>"
            "<joint name=\"" + joint + "\" type=\"continuous\"><parent link=\"base_link\"/>"
            "<child link=\"" + joint + "_link\"/><axis xyz=\"0 1 0\"/></joint>";
  }
  urdf += "<ros2_control name=\"VescSystem\" type=\"system\"><hardware>"
          "<plugin>vesc_nexus/VescSystemHardwareInterface</plugin>"
          "<param name=\"can_interface\">can0</param>"
          "<param name=\"gear_ratio\">2.87742</param>"
          "<param name=\"min_duty\">0.05</param>"
          "<param name=\"control_mode\">" + control_mode + "</param>"
          "<param name=\"command_timeout\">" + std::to_string(kCommandTimeout) + "</param>" +
          extra_hardware_params + "</hardware>";
  for (const auto& [joint, can_id] : kJoints) urdf += jointXml(joint, can_id);
  urdf += "</ros2_control></robot>";
  return urdf;
}

// ─── Подменённая шина ───────────────────────────────────────────────────────

struct FakeBus {
  std::mutex mutex;
  bool open{false};
  int open_calls{0};
  std::vector<can_frame> sent;
  vesc_nexus::CanInterface::FrameCallback receive;

  std::vector<can_frame> take() {
    std::lock_guard<std::mutex> lock(mutex);
    std::vector<can_frame> frames;
    frames.swap(sent);
    return frames;
  }
};

class FakeCan : public vesc_nexus::CanInterface {
public:
  FakeCan(const std::string& name, std::shared_ptr<FakeBus> bus) : CanInterface(name), bus_(std::move(bus)) {}

  bool open() override {
    std::lock_guard<std::mutex> lock(bus_->mutex);
    bus_->open = true;
    ++bus_->open_calls;
    return true;
  }
  void close() override {
    std::lock_guard<std::mutex> lock(bus_->mutex);
    bus_->open = false;
  }
  bool sendFrame(const can_frame& frame) override {
    std::lock_guard<std::mutex> lock(bus_->mutex);
    if (!bus_->open) return false;
    bus_->sent.push_back(frame);
    return true;
  }
  void setReceiveCallback(FrameCallback callback) override { bus_->receive = std::move(callback); }
  bool isOpen() const override { return bus_->open; }

private:
  std::shared_ptr<FakeBus> bus_;
};

class TestableVesc : public vesc_nexus::VescSystemHardwareInterface {
public:
  explicit TestableVesc(std::shared_ptr<FakeBus> bus) : bus_(std::move(bus)) {}

  /// Сообщение HardwareStatus, как его собрал бы таймер публикации ros2_control: шаблон, потом значения.
  control_msgs::msg::HardwareStatus statusMessage() {
    control_msgs::msg::HardwareStatus msg;
    EXPECT_EQ(init_hardware_status_message(msg), hardware_interface::CallbackReturn::SUCCESS);
    EXPECT_EQ(update_hardware_status_message(msg), hardware_interface::return_type::OK);
    return msg;
  }

protected:
  std::unique_ptr<vesc_nexus::CanInterface> makeCanInterface(const std::string& name) override {
    return std::make_unique<FakeCan>(name, bus_);
  }

private:
  std::shared_ptr<FakeBus> bus_;
};

// ─── Кадры VESC ─────────────────────────────────────────────────────────────

int32_t int32Of(const can_frame& frame) {
  return static_cast<int32_t>((static_cast<uint32_t>(frame.data[0]) << 24) |
                              (static_cast<uint32_t>(frame.data[1]) << 16) |
                              (static_cast<uint32_t>(frame.data[2]) << 8) | static_cast<uint32_t>(frame.data[3]));
}

can_frame statusFrame(uint8_t vesc_id, int32_t erpm, int16_t current_x10) {
  can_frame frame{};
  frame.can_id = ((static_cast<canid_t>(vesc_nexus::CAN_PACKET_STATUS) << 8) | vesc_id) | CAN_EFF_FLAG;
  frame.can_dlc = 8;
  const auto e = static_cast<uint32_t>(erpm);
  const auto c = static_cast<uint16_t>(current_x10);
  frame.data[0] = (e >> 24) & 0xFF;
  frame.data[1] = (e >> 16) & 0xFF;
  frame.data[2] = (e >> 8) & 0xFF;
  frame.data[3] = e & 0xFF;
  frame.data[4] = (c >> 8) & 0xFF;
  frame.data[5] = c & 0xFF;
  return frame;
}

can_frame status5Frame(uint8_t vesc_id, int16_t voltage_x10) {
  can_frame frame{};
  frame.can_id = ((static_cast<canid_t>(vesc_nexus::CAN_PACKET_STATUS_5) << 8) | vesc_id) | CAN_EFF_FLAG;
  frame.can_dlc = 8;
  const auto v = static_cast<uint16_t>(voltage_x10);
  frame.data[4] = (v >> 8) & 0xFF;
  frame.data[5] = v & 0xFF;
  return frame;
}

/// Тот кадр SET_DUTY, который для этой скорости отправил бы одиночный VescHandler с параметрами робота.
can_frame expectedDutyFrame(uint8_t vesc_id, double wheel_rad_s) {
  vesc_nexus::VescHandler handler(vesc_id, "reference", kPoles);
  handler.setControlMode(vesc_nexus::ControlMode::DUTY);
  handler.setGearRatio(kGearRatio);
  handler.setMaxRps(kMaxRps);
  handler.setMinDuty(kMinDuty);
  can_frame sent{};
  handler.setSendFrameFunc([&sent](const can_frame& frame) {
    sent = frame;
    return true;
  });
  handler.sendVelocity(wheel_rad_s);
  return sent;
}

/// Скорость колеса, которую одиночный VescHandler выведет из того же STATUS.
double expectedVelocity(uint8_t vesc_id, int32_t erpm) {
  vesc_nexus::VescHandler handler(vesc_id, "reference", kPoles);
  handler.setGearRatio(kGearRatio);
  handler.processCanFrame(statusFrame(vesc_id, erpm, 0));
  return handler.getVelocityRadPerSec();
}

std::map<uint8_t, can_frame> byVesc(const std::vector<can_frame>& frames) {
  std::map<uint8_t, can_frame> last;
  for (const auto& frame : frames) last[vesc_nexus::vescIdFromCanId(frame.can_id)] = frame;
  return last;
}

// ─── Стенд ──────────────────────────────────────────────────────────────────

class VescSystemCycle : public ::testing::Test {
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  /// Часы менеджера: ROS-время, как в Humble; наследник ниже — steady, как controller_manager ros2_control 6.
  virtual rcl_clock_type_t clockType() const { return RCL_ROS_TIME; }
  /// URDF стенда: по умолчанию режим duty, как у робота; наследники меняют режим и параметры.
  virtual std::string urdf() const { return robotUrdf(); }

  void SetUp() override {
    bus_ = std::make_shared<FakeBus>();
    clock_ = std::make_shared<rclcpp::Clock>(clockType());
    rm_ = std::make_unique<hardware_interface::ResourceManager>(clock_, rclcpp::get_logger("vesc_cycle_test"));

    const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf());
    ASSERT_EQ(infos.size(), 1u);
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = infos[0];
    params.clock = clock_;
    params.logger = rclcpp::get_logger(kComponent);
    auto component = std::make_unique<TestableVesc>(bus_);
    vesc_ = component.get();  // владеет ResourceManager, он живёт весь тест
    rm_->import_component(std::move(component), params);

    for (const auto& [joint, can_id] : kJoints) {
      (void)joint;
      last_status_[can_id] = statusFrame(can_id, 0, 0);
      alive_.insert(can_id);
    }
  }

  /// STATUS от VESC: запоминается и дальше повторяется каждым циклом, пока VESC «жив».
  void status(uint8_t can_id, int32_t erpm, int16_t current_x10) {
    last_status_[can_id] = statusFrame(can_id, erpm, current_x10);
    bus_->receive(last_status_[can_id]);
  }

  /// Живые VESC шлют STATUS ~50 Гц — по пакету на цикл стенда.
  void heartbeat() {
    for (const auto& [can_id, frame] : last_status_) {
      if (alive_.count(can_id) != 0) bus_->receive(frame);
    }
  }

  /// Циклы на 50 Гц в течение seconds — с живыми статусами, как у робота.
  void runFor(double seconds) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      cycle();
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

  return_type setState(uint8_t id, const std::string& label) {
    rclcpp_lifecycle::State state(id, label);
    return rm_->set_component_state(kComponent, state);
  }

  void activate() {
    ASSERT_EQ(setState(lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE,
                       hardware_interface::lifecycle_state_names::ACTIVE),
              return_type::OK);
    for (const auto& [joint, can_id] : kJoints) {
      (void)can_id;
      commands_.emplace(joint, rm_->claim_command_interface(joint + "/velocity"));
    }
  }

  void setCommand(const std::string& joint, double value) {
    ASSERT_TRUE(commands_.at(joint).set_value(value));
  }

  void setAll(double value) {
    for (const auto& [joint, can_id] : kJoints) {
      (void)can_id;
      setCommand(joint, value);
    }
  }

  /// Один цикл controller_manager: read(), затем write(). Ни один не должен вернуть ошибку.
  void cycle() {
    heartbeat();
    const auto period = rclcpp::Duration::from_seconds(0.02);
    const auto read = rm_->read(clock_->now(), period);
    ASSERT_EQ(read.result, return_type::OK) << "read() failed: " << read.failed_hardware_names.size();
    const auto write = rm_->write(clock_->now(), period);
    ASSERT_EQ(write.result, return_type::OK) << "write() failed: " << write.failed_hardware_names.size();
  }

  double state(const std::string& name) {
    auto loaned = rm_->claim_state_interface(name);
    const auto value = loaned.get_optional<double>();
    EXPECT_TRUE(value.has_value()) << name;
    return value.value_or(std::numeric_limits<double>::quiet_NaN());
  }

  std::shared_ptr<FakeBus> bus_;
  rclcpp::Clock::SharedPtr clock_;
  std::unique_ptr<hardware_interface::ResourceManager> rm_;
  TestableVesc* vesc_{nullptr};
  std::map<std::string, hardware_interface::LoanedCommandInterface> commands_;
  std::map<uint8_t, can_frame> last_status_;
  std::set<uint8_t> alive_;
};

TEST_F(VescSystemCycle, InterfacesAreTheSameAsBeforeTheLyricalPort) {
  for (const auto& [joint, can_id] : kJoints) {
    (void)can_id;
    EXPECT_TRUE(rm_->command_interface_exists(joint + "/velocity")) << joint;
    for (const char* name : {"position", "velocity", "effort"}) {
      EXPECT_TRUE(rm_->state_interface_exists(joint + "/" + name)) << joint << "/" << name;
    }
  }
  EXPECT_TRUE(rm_->state_interface_exists(vesc_nexus::VescSystemHardwareInterface::kBatteryVoltageInterface));
  // Режим batteries у battery_state_broadcaster 6.x читает <батарея>/battery_voltage.
  EXPECT_TRUE(rm_->state_interface_exists("battery/battery_voltage"));
}

TEST_F(VescSystemCycle, VelocityCommandReachesTheBusAsTheSameDutyFrameEveryCycle) {
  activate();
  ASSERT_TRUE(bus_->open);
  bus_->take();

  setAll(2.0);
  for (int i = 0; i < kCycles; ++i) {
    cycle();
    const auto frames = bus_->take();
    ASSERT_EQ(frames.size(), kJoints.size()) << "cycle " << i;
    for (const auto& [joint, can_id] : kJoints) {
      const auto sent = byVesc(frames);
      ASSERT_EQ(sent.count(can_id), 1u) << joint;
      const auto expected = expectedDutyFrame(can_id, 2.0);
      EXPECT_EQ(sent.at(can_id).can_id, expected.can_id) << joint;
      EXPECT_EQ(vesc_nexus::packetIdFromCanId(sent.at(can_id).can_id), vesc_nexus::CAN_PACKET_SET_DUTY) << joint;
      EXPECT_EQ(int32Of(sent.at(can_id)), int32Of(expected)) << joint;
      EXPECT_GT(int32Of(sent.at(can_id)), 0) << joint;
    }
  }
}

TEST_F(VescSystemCycle, TelemetryBecomesJointStatesAndBatteryVoltage) {
  activate();
  setAll(0.0);
  int16_t voltage_x10 = 252;
  for (const auto& [joint, can_id] : kJoints) {
    (void)joint;
    status(can_id, 1500, 25);                            // 1500 ERPM, 2.5 А
    bus_->receive(status5Frame(can_id, voltage_x10--));  // 25.2, 25.1, 25.0, 24.9 В
  }
  cycle();
  for (const auto& [joint, can_id] : kJoints) {
    EXPECT_NEAR(state(joint + "/velocity"), expectedVelocity(can_id, 1500), 1e-9) << joint;
    EXPECT_GT(state(joint + "/velocity"), 0.0) << joint;
    EXPECT_DOUBLE_EQ(state(joint + "/effort"), 2.5) << joint;
    EXPECT_TRUE(std::isfinite(state(joint + "/position"))) << joint;
  }
  // battery/voltage и battery/battery_voltage — минимум по VESC, приславшим STATUS_5.
  EXPECT_NEAR(state(vesc_nexus::VescSystemHardwareInterface::kBatteryVoltageInterface), 24.9, 1e-9);
  EXPECT_NEAR(state(vesc_nexus::VescSystemHardwareInterface::kBatteryStateVoltageInterface), 24.9, 1e-9);
}

TEST_F(VescSystemCycle, NonFiniteCommandIsSentAsZeroAndResetInTheInterface) {
  activate();
  setAll(2.0);
  cycle();
  bus_->take();

  const std::string joint = "left_front_wheel_joint";
  setCommand(joint, std::numeric_limits<double>::quiet_NaN());
  cycle();
  const auto sent = byVesc(bus_->take());
  ASSERT_EQ(sent.count(kJoints.at(joint)), 1u);
  EXPECT_EQ(int32Of(sent.at(kJoints.at(joint))), 0) << "NaN должен уйти явным нулём";
  const auto command = commands_.at(joint).get_optional<double>();
  ASSERT_TRUE(command.has_value());
  EXPECT_EQ(command.value(), 0.0);
  // Остальные колёса команду сохранили.
  EXPECT_GT(int32Of(sent.at(kJoints.at("right_rear_wheel_joint"))), 0);
}

TEST_F(VescSystemCycle, ZeroCommandsGoQuietAfterTheCommandTimeout) {
  activate();
  setAll(2.0);
  cycle();
  setAll(0.0);
  bus_->take();

  // Сразу после остановки — явные нули, пока не истёк таймаут команд.
  cycle();
  auto frames = bus_->take();
  ASSERT_EQ(frames.size(), kJoints.size());
  for (const auto& frame : frames) EXPECT_EQ(int32Of(frame), 0);

  std::this_thread::sleep_for(std::chrono::duration<double>(kCommandTimeout + 0.1));
  for (int i = 0; i < 5; ++i) cycle();
  EXPECT_TRUE(bus_->take().empty()) << "после таймаута команд на шину ничего не уходит, VESC отпускает мотор";
}

TEST_F(VescSystemCycle, DeactivationStopsEveryMotor) {
  activate();
  setAll(2.0);
  cycle();
  bus_->take();

  ASSERT_EQ(setState(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                     hardware_interface::lifecycle_state_names::INACTIVE),
            return_type::OK);
  const auto sent = byVesc(bus_->take());
  ASSERT_EQ(sent.size(), kJoints.size());
  for (const auto& [id, frame] : sent) EXPECT_EQ(int32Of(frame), 0) << "VESC " << int(id);
}

// ─── Сторож статусов VESC (#6619) ───────────────────────────────────────────

using control_msgs::msg::GenericHardwareState;

/// Все кадры — нулевой duty (явный ноль или ничего).
void expectNoDrive(const std::vector<can_frame>& frames, const std::string& when) {
  for (const auto& frame : frames) {
    EXPECT_EQ(int32Of(frame), 0) << when << ": VESC " << int(vesc_nexus::vescIdFromCanId(frame.can_id));
  }
}

TEST_F(VescSystemCycle, SilentVescStopsEveryWheelAndIsReportedInHardwareStatus) {
  activate();
  setAll(2.0);
  runFor(0.2);
  ASSERT_FALSE(vesc_->statusFailStop());
  bus_->take();

  // left_rear (81) замолчал: обрыв CAN или VESC без питания.
  alive_.erase(81);
  std::this_thread::sleep_for(std::chrono::duration<double>(kStatusTimeout + 0.05));
  cycle();
  EXPECT_TRUE(vesc_->statusFailStop());
  const auto sent = byVesc(bus_->take());
  ASSERT_EQ(sent.size(), kJoints.size()) << "явный ноль каждому колесу, не только молчащему";
  for (const auto& [id, frame] : sent) EXPECT_EQ(int32Of(frame), 0) << "VESC " << int(id);
  // Команду контроллера драйвер не переписывает — только не исполняет.
  EXPECT_EQ(commands_.at("left_rear_wheel_joint").get_optional<double>().value_or(0.0), 2.0);

  const auto msg = vesc_->statusMessage();
  ASSERT_EQ(msg.hardware_device_states.size(), kJoints.size());
  for (const auto& device : msg.hardware_device_states) {
    ASSERT_EQ(device.hardware_status.size(), 1u) << device.device_id;
    const auto& generic = device.hardware_status[0];
    const bool silent = device.device_id == "left_rear_wheel_joint";
    EXPECT_EQ(generic.health_status, silent ? GenericHardwareState::HEALTH_ERROR : GenericHardwareState::HEALTH_OK)
      << device.device_id;
    EXPECT_EQ(generic.connectivity_status,
              silent ? GenericHardwareState::CONNECT_DOWN : GenericHardwareState::CONNECT_UP)
      << device.device_id;
    ASSERT_EQ(generic.state_details.size(), 2u);
    EXPECT_EQ(generic.state_details[1].key, "fail_stop");
    EXPECT_EQ(generic.state_details[1].value, "true") << device.device_id;
  }
}

TEST_F(VescSystemCycle, WheelsResumeOnlyAfterStatusesAreBackForTheRecoveryTime) {
  activate();
  setAll(2.0);
  runFor(0.1);
  alive_.erase(94);
  std::this_thread::sleep_for(std::chrono::duration<double>(kStatusTimeout + 0.05));
  cycle();
  ASSERT_TRUE(vesc_->statusFailStop());

  // Статусы вернулись: до status_recovery колёса стоят — явные нули до таймаута команд, потом тишина.
  alive_.insert(94);
  const auto back = std::chrono::steady_clock::now();
  bus_->take();
  runFor(kStatusRecovery - 0.2);
  EXPECT_TRUE(vesc_->statusFailStop()) << "назад не раньше status_recovery ровных статусов";
  expectNoDrive(bus_->take(), "до status_recovery");

  while (std::chrono::steady_clock::now() - back < std::chrono::duration<double>(kStatusRecovery + 0.1)) {
    cycle();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_FALSE(vesc_->statusFailStop());
  bus_->take();
  cycle();
  const auto sent = byVesc(bus_->take());
  ASSERT_EQ(sent.size(), kJoints.size());
  for (const auto& [id, frame] : sent) {
    EXPECT_EQ(int32Of(frame), int32Of(expectedDutyFrame(id, 2.0))) << "VESC " << int(id) << ": команда снова идёт";
  }
  for (const auto& device : vesc_->statusMessage().hardware_device_states) {
    EXPECT_EQ(device.hardware_status[0].health_status, GenericHardwareState::HEALTH_OK) << device.device_id;
    EXPECT_EQ(device.hardware_status[0].state_details[1].value, "false") << device.device_id;
  }
}

TEST_F(VescSystemCycle, StatusFlickerShorterThanRecoveryKeepsTheStop) {
  activate();
  setAll(2.0);
  runFor(0.1);
  alive_.erase(49);
  std::this_thread::sleep_for(std::chrono::duration<double>(kStatusTimeout + 0.05));
  cycle();
  ASSERT_TRUE(vesc_->statusFailStop());
  bus_->take();

  // 0,3 с статусов, снова тишина, снова 0,3 с: ровных 0,5 с подряд не было — стоп держится.
  alive_.insert(49);
  runFor(0.3);
  alive_.erase(49);
  std::this_thread::sleep_for(std::chrono::duration<double>(kStatusTimeout + 0.05));
  cycle();
  alive_.insert(49);
  runFor(0.3);
  EXPECT_TRUE(vesc_->statusFailStop());
  expectNoDrive(bus_->take(), "мигание статусов");
}

TEST_F(VescSystemCycle, VescThatNeverReportedStopsTheWheelsAfterTheTimeoutFromActivation) {
  alive_.erase(124);  // right_rear не прислал ни одного STATUS
  activate();
  bus_->take();
  setAll(2.0);
  cycle();  // сразу после активации — в пределах status_timeout: VESC ещё может не успеть
  EXPECT_FALSE(vesc_->statusFailStop());
  EXPECT_GT(int32Of(byVesc(bus_->take()).at(124)), 0);

  std::this_thread::sleep_for(std::chrono::duration<double>(kStatusTimeout + 0.05));
  cycle();
  EXPECT_TRUE(vesc_->statusFailStop());
  const auto sent = byVesc(bus_->take());
  ASSERT_EQ(sent.size(), kJoints.size());
  for (const auto& [id, frame] : sent) EXPECT_EQ(int32Of(frame), 0) << "VESC " << int(id);
}

// Жив VESC по любому своему статусу (STATUS 1/2/4/5), а не только по STATUS_1: потерянные на шине кадры STATUS_1
// (MCP2515 робота переполняется на ~0,03 % кадров) не должны выглядеть молчанием (krikz/rob_box_project#6714).
TEST_F(VescSystemCycle, VescReportingOnlyOtherStatusPacketsIsAlive) {
  last_status_[81] = status5Frame(81, 252);  // left_rear шлёт только STATUS_5
  activate();
  setAll(2.0);
  runFor(kStatusTimeout + 0.15);
  EXPECT_FALSE(vesc_->statusFailStop());
  for (const auto& device : vesc_->statusMessage().hardware_device_states) {
    EXPECT_EQ(device.hardware_status[0].health_status, GenericHardwareState::HEALTH_OK) << device.device_id;
  }

  // Замолчал совсем — стоп, как и раньше.
  alive_.erase(81);
  std::this_thread::sleep_for(std::chrono::duration<double>(kStatusTimeout + 0.05));
  cycle();
  EXPECT_TRUE(vesc_->statusFailStop());
}

TEST_F(VescSystemCycle, HardwareStatusListsEveryVescAndIsUnknownUntilActive) {
  auto msg = vesc_->statusMessage();
  EXPECT_EQ(msg.hardware_id, kComponent);
  ASSERT_EQ(msg.hardware_device_states.size(), kJoints.size());
  for (const auto& device : msg.hardware_device_states) {
    ASSERT_EQ(kJoints.count(device.device_id), 1u) << device.device_id;
    ASSERT_EQ(device.hardware_status.size(), 1u);
    const auto& generic = device.hardware_status[0];
    EXPECT_EQ(generic.manufacturer, "VESC");
    EXPECT_EQ(generic.model, "CAN id " + std::to_string(kJoints.at(device.device_id)));
    EXPECT_EQ(generic.health_status, GenericHardwareState::HEALTH_UNKNOWN) << "не активен — судить не о чем";
    EXPECT_EQ(generic.state_details[0].key, "status_age_ms");
  }

  activate();
  runFor(0.1);
  msg = vesc_->statusMessage();
  for (const auto& device : msg.hardware_device_states) {
    const auto& generic = device.hardware_status[0];
    EXPECT_EQ(generic.health_status, GenericHardwareState::HEALTH_OK) << device.device_id;
    EXPECT_EQ(generic.connectivity_status, GenericHardwareState::CONNECT_UP) << device.device_id;
    EXPECT_LT(std::stod(generic.state_details[0].value), kStatusTimeout * 1000.0) << device.device_id;
    EXPECT_EQ(generic.state_details[1].value, "false");
  }
}

TEST(VescSystemParameters, StatusTimeoutAndRecoveryMustBePositive) {
  for (const std::string bad : {"<param name=\"status_timeout\">0</param>", "<param name=\"status_recovery\">-1</param>",
                                "<param name=\"status_timeout\">abc</param>"}) {
    const auto infos = hardware_interface::parse_control_resources_from_urdf(robotUrdf(bad));
    ASSERT_EQ(infos.size(), 1u);
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = infos[0];
    params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    params.logger = rclcpp::get_logger(kComponent);
    TestableVesc vesc(std::make_shared<FakeBus>());
    EXPECT_EQ(vesc.init(params), hardware_interface::CallbackReturn::ERROR) << bad;
  }
}

// Приоритет потока приёма CAN (krikz/rob_box_project#6714): целое 0–98, 0 — обычный поток; по умолчанию 49.
TEST(VescSystemParameters, CanReceivePriorityIsAnIntegerUpTo98) {
  auto initWith = [](const std::string& extra) {
    const auto infos = hardware_interface::parse_control_resources_from_urdf(robotUrdf(extra));
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = infos.at(0);
    params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    params.logger = rclcpp::get_logger(kComponent);
    TestableVesc vesc(std::make_shared<FakeBus>());
    return vesc.init(params);
  };
  for (const std::string bad : {"<param name=\"can_rx_priority\">99</param>", "<param name=\"can_rx_priority\">-1</param>",
                                "<param name=\"can_rx_priority\">1.5</param>", "<param name=\"can_rx_priority\">high</param>"}) {
    EXPECT_EQ(initWith(bad), hardware_interface::CallbackReturn::ERROR) << bad;
  }
  for (const std::string good : {"", "<param name=\"can_rx_priority\">0</param>", "<param name=\"can_rx_priority\">49</param>"}) {
    EXPECT_EQ(initWith(good), hardware_interface::CallbackReturn::SUCCESS) << good;
  }
}

// controller_manager ros2_control 6 (Lyrical) ведёт цикл по steady-часам («Using Steady (Monotonic) clock for triggering
// controller manager cycles»): и ResourceManager, и время в read()/write() — steady. На роботе 20.12.2026 первый же
// write() бросил «can't subtract times with different time sources [3 != 1]»: время последней команды хранилось в
// ROS-часах. Железо ушло в ошибку и закрыло CAN, joint_state_broadcaster не активировался, колёсной одометрии не было.
class VescSystemCycleSteady : public VescSystemCycle {
protected:
  rcl_clock_type_t clockType() const override { return RCL_STEADY_TIME; }
};

TEST_F(VescSystemCycleSteady, SteadyClockOfTheLyricalControllerManagerKeepsTheCycleAlive) {
  activate();
  bus_->take();

  // Нулевые команды с самого старта: ни исключения, ни кадров.
  for (int i = 0; i < 5; ++i) cycle();
  EXPECT_TRUE(bus_->take().empty());

  setAll(2.0);
  for (int i = 0; i < 10; ++i) cycle();
  EXPECT_EQ(byVesc(bus_->take()).size(), kJoints.size());

  // Остановка: явные нули до таймаута команд, потом тишина — как и на ROS-часах.
  setAll(0.0);
  cycle();
  const auto frames = bus_->take();
  ASSERT_EQ(frames.size(), kJoints.size());
  for (const auto& frame : frames) EXPECT_EQ(int32Of(frame), 0);
  std::this_thread::sleep_for(std::chrono::duration<double>(kCommandTimeout + 0.1));
  for (int i = 0; i < 5; ++i) cycle();
  EXPECT_TRUE(bus_->take().empty());
  EXPECT_TRUE(bus_->open) << "write() не должен уводить железо в ошибку и закрывать CAN";
}

// ─── Режим speed: регулятор скорости колеса в драйвере (krikz/rob_box_project#6733) ──────────────────────────────

constexpr double kMaxRpsVoltage = 41.0;  // В: при этом напряжении снят max_rps (стенд)

/// Скорость колеса при duty 1 по калибровке стенда, рад/с.
double speedAtFullDuty() { return kMaxRps * 2.0 * M_PI / kGearRatio; }

/// duty из кадра SET_DUTY.
double dutyOf(const can_frame& frame) { return int32Of(frame) / 100000.0; }

class VescSystemCycleSpeed : public VescSystemCycle {
protected:
  rcl_clock_type_t clockType() const override { return RCL_STEADY_TIME; }
  std::string urdf() const override {
    return robotUrdf("<param name=\"max_rps_voltage\">" + std::to_string(kMaxRpsVoltage) + "</param>", "speed");
  }

  /// Цикл, в котором каждое колесо «крутится» с заданной скоростью (рад/с): STATUS с соответствующим eRPM и током.
  void cycleWithWheelsAt(double wheel_rad_s, int16_t current_x10 = 0) {
    for (const auto& [joint, can_id] : kJoints) {
      (void)joint;
      last_status_[can_id] = statusFrame(can_id, erpmAt(wheel_rad_s), current_x10);
    }
    cycle();
  }

  /// То же, но у одного VESC оценка eRPM провалилась до доли share от настоящей (#6750).
  void cycleWithDip(double wheel_rad_s, uint8_t dipped, double share) {
    for (const auto& [joint, can_id] : kJoints) {
      (void)joint;
      last_status_[can_id] = statusFrame(can_id, erpmAt(can_id == dipped ? share * wheel_rad_s : wheel_rad_s), 0);
    }
    cycle();
  }

private:
  static int32_t erpmAt(double wheel_rad_s) {
    return static_cast<int32_t>(std::lround(wheel_rad_s / (2.0 * M_PI) * kGearRatio * (kPoles / 2) * 60.0));
  }
};

// Первый шаг с места — одна калибровка: duty = ω·gear_ratio / (2π·max_rps), без прежней добавки min_duty 0,05.
TEST_F(VescSystemCycleSpeed, StartIsTheCalibrationWithoutMinDuty) {
  activate();
  bus_->take();
  const double command = 0.025 / 0.1143;  // 0,025 м/с: у duty с min_duty робот ехал 0,11 м/с
  setAll(command);
  cycle();
  const auto sent = byVesc(bus_->take());
  ASSERT_EQ(sent.size(), kJoints.size());
  for (const auto& [id, frame] : sent) {
    EXPECT_EQ(vesc_nexus::packetIdFromCanId(frame.can_id), vesc_nexus::CAN_PACKET_SET_DUTY) << "VESC " << int(id);
    EXPECT_NEAR(dutyOf(frame), command / speedAtFullDuty(), 2e-5) << "VESC " << int(id);
    EXPECT_LT(dutyOf(frame), 0.01) << "VESC " << int(id) << ": min_duty в режиме speed не прибавляется";
  }
}

// Колесо не идёт (стоит на месте): регулятор добавляет duty, но не больше своего потолка.
TEST_F(VescSystemCycleSpeed, StalledWheelGetsMoreDutyUpToTheLimitAndIsReported) {
  activate();
  const double command = 0.1 / 0.1143;
  setAll(command);
  for (int i = 0; i < 150; ++i) cycleWithWheelsAt(0.0);  // 3 с на 50 Гц
  const auto sent = byVesc(bus_->take());
  ASSERT_EQ(sent.size(), kJoints.size());
  const double feedforward = command / speedAtFullDuty();
  const vesc_nexus::WheelSpeedRegulatorConfig defaults;
  for (const auto& [id, frame] : sent) {
    EXPECT_NEAR(dutyOf(frame), feedforward * (1.0 + defaults.kp) + defaults.integral_limit, 2e-5) << "VESC " << int(id);
  }
  for (std::size_t i = 0; i < kJoints.size(); ++i) EXPECT_TRUE(vesc_->speedRegulatorSaturated(i)) << i;

  // Нулевая команда: явный ноль и сброс поправки; следующий старт — снова от одной калибровки.
  setAll(0.0);
  cycleWithWheelsAt(0.0);
  for (const auto& frame : bus_->take()) EXPECT_EQ(int32Of(frame), 0);
  for (std::size_t i = 0; i < kJoints.size(); ++i) EXPECT_FALSE(vesc_->speedRegulatorSaturated(i)) << i;
  setAll(command);
  cycleWithWheelsAt(0.0);
  for (const auto& frame : bus_->take()) EXPECT_NEAR(dutyOf(frame), feedforward, 2e-5);
}

// Колесо идёт ровно с командой: поправка не копится, duty остаётся калибровочным.
TEST_F(VescSystemCycleSpeed, WheelAtTheCommandKeepsTheCalibrationDuty) {
  activate();
  const double command = 0.2 / 0.1143;
  setAll(command);
  for (int i = 0; i < 100; ++i) cycleWithWheelsAt(command);
  for (const auto& frame : byVesc(bus_->take())) {
    EXPECT_NEAR(dutyOf(frame.second), command / speedAtFullDuty(), 0.002) << "VESC " << int(frame.first);
  }
}

// Батарея села: на 33 В при калибровке на 41 В тот же заказ требует в 41/33 раза больше duty.
TEST_F(VescSystemCycleSpeed, LowBatteryRaisesTheFeedforward) {
  activate();
  for (const auto& [joint, can_id] : kJoints) {
    (void)joint;
    bus_->receive(status5Frame(can_id, 330));
  }
  const double command = 0.1 / 0.1143;
  setAll(command);
  cycle();
  for (const auto& frame : byVesc(bus_->take())) {
    EXPECT_NEAR(dutyOf(frame.second), command / speedAtFullDuty() * kMaxRpsVoltage / 33.0, 2e-5)
      << "VESC " << int(frame.first);
  }
}

// Ложный провал eRPM (#6750): вал крутится, а оценка в STATUS рухнула на ~0,1 с. Хода регулятор не добавляет, в
// состояние joint идёт прежняя скорость.
TEST_F(VescSystemCycleSpeed, FalseDipMovesNeitherTheDutyNorTheJointSpeed) {
  activate();
  const double command = 0.05 / 0.1143;
  setAll(command);
  for (int i = 0; i < 50; ++i) cycleWithWheelsAt(command);
  const double duty = dutyOf(byVesc(bus_->take()).at(124));
  const double speed = state("right_rear_wheel_joint/velocity");
  EXPECT_NEAR(speed, command, 0.005);

  for (int i = 0; i < 6; ++i) {
    cycleWithDip(command, 124, 0.3);
    EXPECT_NEAR(dutyOf(byVesc(bus_->take()).at(124)), duty, 1e-4) << "цикл " << i;
    EXPECT_NEAR(state("right_rear_wheel_joint/velocity"), speed, 1e-9) << "цикл " << i;
  }
  cycleWithWheelsAt(command);
  EXPECT_NEAR(dutyOf(byVesc(bus_->take()).at(124)), duty, 1e-4);
}

// В провале регулятору говорят «замера нет», а не «скорость прежняя»: набранная поправка замирает. Колёса здесь идут
// быстрее команды, и у исправного поправка тем временем продолжает убывать.
TEST_F(VescSystemCycleSpeed, RegulatorHoldsItsCorrectionDuringTheFalseDip) {
  activate();
  const double command = 0.05 / 0.1143;
  setAll(command);
  for (int i = 0; i < 20; ++i) cycleWithWheelsAt(1.2 * command);
  bus_->take();

  cycleWithDip(1.2 * command, 124, 0.3);
  const auto first = byVesc(bus_->take());
  for (int i = 0; i < 5; ++i) {
    cycleWithDip(1.2 * command, 124, 0.3);
    EXPECT_EQ(int32Of(byVesc(bus_->take()).at(124)), int32Of(first.at(124))) << "цикл " << i;
  }
  cycleWithWheelsAt(1.2 * command);
  EXPECT_LT(int32Of(byVesc(bus_->take()).at(49)), int32Of(first.at(49)) - 50);
}

// speed_dip_hold=0 — прежнее поведение: каждому замеру верят, и провал в шесть циклов добавляет треть хода.
class VescSystemCycleSpeedNoDipHold : public VescSystemCycleSpeed {
protected:
  std::string urdf() const override {
    return robotUrdf("<param name=\"max_rps_voltage\">41.0</param><param name=\"speed_dip_hold\">0</param>", "speed");
  }
};

TEST_F(VescSystemCycleSpeedNoDipHold, EveryStatusIsTrusted) {
  activate();
  const double command = 0.05 / 0.1143;
  setAll(command);
  for (int i = 0; i < 50; ++i) cycleWithWheelsAt(command);
  const double duty = dutyOf(byVesc(bus_->take()).at(124));

  for (int i = 0; i < 6; ++i) cycleWithDip(command, 124, 0.3);
  const auto sent = byVesc(bus_->take());
  EXPECT_GT(dutyOf(sent.at(124)), 1.25 * duty);
  EXPECT_NEAR(dutyOf(sent.at(49)), duty, 1e-4);
  EXPECT_NEAR(state("right_rear_wheel_joint/velocity"), 0.3 * command, 0.005);
}

// Сторож статусов (#6619) в режиме speed тот же: молчит VESC — ноль всем.
TEST_F(VescSystemCycleSpeed, SilentVescStillStopsEveryWheel) {
  activate();
  setAll(1.0);
  runFor(0.2);
  bus_->take();
  alive_.erase(124);
  std::this_thread::sleep_for(std::chrono::duration<double>(kStatusTimeout + 0.05));
  cycle();
  EXPECT_TRUE(vesc_->statusFailStop());
  const auto sent = byVesc(bus_->take());
  ASSERT_EQ(sent.size(), kJoints.size());
  for (const auto& [id, frame] : sent) EXPECT_EQ(int32Of(frame), 0) << "VESC " << int(id);
}

TEST(VescSystemParameters, SpeedRegulatorParametersAreChecked) {
  auto initWith = [](const std::string& extra, const std::string& mode) {
    const auto infos = hardware_interface::parse_control_resources_from_urdf(robotUrdf(extra, mode));
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = infos.at(0);
    params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    params.logger = rclcpp::get_logger(kComponent);
    TestableVesc vesc(std::make_shared<FakeBus>());
    return vesc.init(params);
  };
  for (const std::string bad :
       {"<param name=\"speed_kp\">-0.1</param>", "<param name=\"speed_ki\">fast</param>",
        "<param name=\"speed_integral_limit\">1.5</param>", "<param name=\"speed_response_time\">-1</param>",
        "<param name=\"max_rps_voltage\">0</param>", "<param name=\"telemetry_log_period\">-5</param>",
        "<param name=\"telemetry_log_period\">often</param>", "<param name=\"speed_dip_hold\">-1</param>",
        "<param name=\"speed_dip_hold\">5</param>"}) {
    EXPECT_EQ(initWith(bad, "speed"), hardware_interface::CallbackReturn::ERROR) << bad;
  }
  EXPECT_EQ(initWith("", "turbo"), hardware_interface::CallbackReturn::ERROR);
  for (const std::string good :
       {"", "<param name=\"speed_kp\">0.2</param><param name=\"speed_ki\">5</param>",
        "<param name=\"speed_integral_limit\">0</param><param name=\"speed_response_time\">0</param>",
        "<param name=\"max_rps_voltage\">41.0</param>", "<param name=\"telemetry_log_period\">0</param>",
        "<param name=\"telemetry_log_period\">60</param>", "<param name=\"speed_dip_hold\">0</param>",
        "<param name=\"speed_dip_hold\">0.25</param>"}) {
    EXPECT_EQ(initWith(good, "speed"), hardware_interface::CallbackReturn::SUCCESS) << good;
    EXPECT_EQ(initWith(good, "duty"), hardware_interface::CallbackReturn::SUCCESS) << good;
  }
}

// ─── Сводка колёс в журнал (krikz/rob_box_project#4283) ───────────────────────────────────────────────────────────

std::mutex g_log_mutex;
std::vector<std::string> g_log_lines;
rcutils_logging_output_handler_t g_previous_handler = nullptr;

void captureLog(const rcutils_log_location_t* location, int severity, const char* name, rcutils_time_point_value_t time,
                const char* format, va_list* args) {
  va_list copy;
  va_copy(copy, *args);
  char buffer[2048];
  std::vsnprintf(buffer, sizeof(buffer), format, copy);
  va_end(copy);
  {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_log_lines.emplace_back(buffer);
  }
  if (g_previous_handler) g_previous_handler(location, severity, name, time, format, args);
}

class VescSystemCycleTelemetry : public VescSystemCycleSpeed {
protected:
  std::string urdf() const override {
    return robotUrdf("<param name=\"max_rps_voltage\">41.0</param><param name=\"telemetry_log_period\">1.0</param>",
                     "speed");
  }
  void SetUp() override {
    VescSystemCycleSpeed::SetUp();
    std::lock_guard<std::mutex> lock(g_log_mutex);
    g_log_lines.clear();
    g_previous_handler = rcutils_logging_get_output_handler();
    rcutils_logging_set_output_handler(captureLog);
  }
  void TearDown() override {
    rcutils_logging_set_output_handler(g_previous_handler);
    VescSystemCycleSpeed::TearDown();
  }
  std::vector<std::string> telemetryLines() {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    std::vector<std::string> out;
    for (const auto& line : g_log_lines) {
      if (line.rfind("wheel_telemetry", 0) == 0) out.push_back(line);
    }
    return out;
  }
};

TEST_F(VescSystemCycleTelemetry, MovingWheelsGiveOneLogfmtLinePerWindow) {
  activate();
  const double command = 0.1 / 0.1143;
  setAll(command);
  for (int i = 0; i < 160; ++i) cycleWithWheelsAt(command);  // 3,2 с хода при окне 1 с
  const auto lines = telemetryLines();
  ASSERT_EQ(lines.size(), 3u);
  // 0,1 м/с = 0,875 рад/с колеса; eRPM в STATUS целый — 0,876.
  for (const char* key : {" window_s=1.0", " moving_s=1.0", " left_front_w=0.87", " right_rear_w=0.87",
                          " left_front_corr=", " left_rear_sat=0.00", " left_front_duty="}) {
    EXPECT_NE(lines.back().find(key), std::string::npos) << key << " в «" << lines.back() << "»";
  }
}

// Ток — как в кадре STATUS: VESC и при езде назад шлёт тягу плюсом.
TEST_F(VescSystemCycleTelemetry, PullingBackwardsIsPositiveCurrent) {
  activate();
  const double command = -0.1 / 0.1143;
  setAll(command);
  for (int i = 0; i < 60; ++i) cycleWithWheelsAt(command, 5);  // 0,5 А
  const auto lines = telemetryLines();
  ASSERT_EQ(lines.size(), 1u);
  for (const char* key : {" left_front_i=0.50", " right_rear_i=0.50", " left_front_w=0.87"}) {
    EXPECT_NE(lines[0].find(key), std::string::npos) << key << " в «" << lines[0] << "»";
  }
}

// Ложные провалы eRPM (#6750) — в сводке счётчиком: растёт — смотреть датчики Холла этого колеса и их разъём.
TEST_F(VescSystemCycleTelemetry, FalseDipsAreCountedPerWheel) {
  activate();
  const double command = 0.05 / 0.1143;
  setAll(command);
  for (int i = 0; i < 60; ++i) {
    if (i == 20 || i == 40) {
      cycleWithDip(command, 49, 0.3);
    } else {
      cycleWithWheelsAt(command);
    }
  }
  const auto lines = telemetryLines();
  ASSERT_EQ(lines.size(), 1u);
  EXPECT_NE(lines[0].find(" left_front_dips=2"), std::string::npos) << lines[0];
  EXPECT_NE(lines[0].find(" right_rear_dips=0"), std::string::npos) << lines[0];
}

TEST_F(VescSystemCycleTelemetry, StandingWheelsWriteNothing) {
  activate();
  setAll(0.0);
  for (int i = 0; i < 160; ++i) cycleWithWheelsAt(0.0);
  EXPECT_TRUE(telemetryLines().empty());
}

}  // namespace
