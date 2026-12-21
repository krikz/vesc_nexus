#include "vesc_nexus/can_interface.hpp"

#include <linux/can/raw.h>
#include <net/if.h>
#include <pthread.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <utility>

#include <rclcpp/rclcpp.hpp>

namespace vesc_nexus {
namespace {

rclcpp::Logger logger() { return rclcpp::get_logger("CanInterface"); }

rclcpp::Clock& throttleClock() {
  static rclcpp::Clock clock(RCL_STEADY_TIME);
  return clock;
}

/// Таймаут read(): поток приёма периодически просыпается и замечает close().
constexpr long kReceiveTimeoutUs = 100000;  // 100 мс

}  // namespace

CanInterface::CanInterface(std::string interface_name) : interface_name_(std::move(interface_name)) {}

CanInterface::~CanInterface() { close(); }

void CanInterface::setReceiveCallback(FrameCallback callback) { callback_ = std::move(callback); }

bool CanInterface::open() {
  if (running_) return true;

  socket_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (socket_ < 0) {
    RCLCPP_ERROR(logger(), "socket(PF_CAN, SOCK_RAW): %s", std::strerror(errno));
    return false;
  }

  ifreq ifr{};
  std::strncpy(ifr.ifr_name, interface_name_.c_str(), IFNAMSIZ - 1);
  if (::ioctl(socket_, SIOCGIFINDEX, &ifr) < 0) {
    RCLCPP_ERROR(logger(), "CAN interface '%s' not found: %s", interface_name_.c_str(), std::strerror(errno));
    ::close(socket_);
    socket_ = -1;
    return false;
  }

  timeval timeout{};
  timeout.tv_usec = kReceiveTimeoutUs;
  if (::setsockopt(socket_, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) {
    RCLCPP_WARN(logger(), "setsockopt(SO_RCVTIMEO) failed: %s — close() may block until the next frame",
                std::strerror(errno));
  }

  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(socket_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    RCLCPP_ERROR(logger(), "bind('%s'): %s", interface_name_.c_str(), std::strerror(errno));
    ::close(socket_);
    socket_ = -1;
    return false;
  }

  running_ = true;
  receive_thread_ = std::thread(&CanInterface::receiveLoop, this);
  applyReceivePriority();
  RCLCPP_INFO(logger(), "CAN interface '%s' opened", interface_name_.c_str());
  return true;
}

// Статусы VESC сторож судит по времени разбора кадра: обычный поток под нагрузкой опаздывает, и сторож видит
// «тишину» при живой шине (робот 21.12.2026, старт стека: 120 мс, krikz/rob_box_project#6714). SCHED_FIFO ниже
// цикла controller_manager (50) этот поток из очереди не выпускает. Нет права — поток остаётся обычным.
void CanInterface::applyReceivePriority() {
  receive_realtime_ = false;
  if (receive_priority_ <= 0) return;
  sched_param param{};
  param.sched_priority = receive_priority_;
  const int error = ::pthread_setschedparam(receive_thread_.native_handle(), SCHED_FIFO, &param);
  if (error == 0) {
    receive_realtime_ = true;
    RCLCPP_INFO(logger(), "CAN '%s': receive thread SCHED_FIFO %d", interface_name_.c_str(), receive_priority_);
  } else {
    RCLCPP_WARN(logger(),
                "CAN '%s': receive thread stays SCHED_OTHER (SCHED_FIFO %d: %s) — under CPU load VESC statuses "
                "may be processed late",
                interface_name_.c_str(), receive_priority_, std::strerror(error));
  }
}

void CanInterface::close() {
  if (!running_ && socket_ < 0) return;

  running_ = false;
  if (receive_thread_.joinable()) receive_thread_.join();

  std::lock_guard<std::mutex> lock(send_mutex_);
  if (socket_ >= 0) {
    ::close(socket_);
    socket_ = -1;
  }
  RCLCPP_INFO(logger(), "CAN interface '%s' closed", interface_name_.c_str());
}

bool CanInterface::sendFrame(const can_frame& frame) {
  std::lock_guard<std::mutex> lock(send_mutex_);
  if (!running_ || socket_ < 0) {
    RCLCPP_WARN_THROTTLE(logger(), throttleClock(), 5000, "sendFrame: interface '%s' is not open",
                         interface_name_.c_str());
    return false;
  }

  const ssize_t written = ::write(socket_, &frame, sizeof(frame));
  if (written != static_cast<ssize_t>(sizeof(frame))) {
    RCLCPP_WARN_THROTTLE(logger(), throttleClock(), 5000, "write('%s') failed: %s", interface_name_.c_str(),
                         std::strerror(errno));
    return false;
  }
  return true;
}

void CanInterface::receiveLoop() {
  can_frame frame{};
  while (running_) {
    const ssize_t received = ::read(socket_, &frame, sizeof(frame));
    if (received == static_cast<ssize_t>(sizeof(frame))) {
      if (callback_) callback_(frame);
    } else if (received < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
      RCLCPP_ERROR(logger(), "read('%s') failed: %s — receive loop stopped", interface_name_.c_str(),
                   std::strerror(errno));
      break;
    }
  }
}

}  // namespace vesc_nexus
