// Обёртка над SocketCAN: один RAW-сокет, фоновый поток приёма, потокобезопасная отправка.
// Методы виртуальные: тест цикла ros2_control (test/test_system_cycle.cpp) подменяет шину без SocketCAN.
#pragma once

#include <linux/can.h>

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace vesc_nexus {

class CanInterface {
public:
  using FrameCallback = std::function<void(const can_frame&)>;

  explicit CanInterface(std::string interface_name);
  virtual ~CanInterface();

  CanInterface(const CanInterface&) = delete;
  CanInterface& operator=(const CanInterface&) = delete;

  /// Открыть сокет и запустить поток приёма. Повторный вызов на открытом интерфейсе — no-op, true.
  virtual bool open();

  /// Остановить поток приёма и закрыть сокет. Безопасно вызывать повторно.
  virtual void close();

  /// Отправить фрейм. false — интерфейс закрыт или write() не удался (ошибка логируется с троттлингом).
  virtual bool sendFrame(const can_frame& frame);

  /// Колбэк вызывается из потока приёма. Устанавливать до open().
  virtual void setReceiveCallback(FrameCallback callback);

  /// Приоритет SCHED_FIFO потока приёма (1–98), 0 — обычный поток (SCHED_OTHER). Применяется в open(), задавать до
  /// него. Без права на реальное время поток остаётся обычным, open() не падает (krikz/rob_box_project#6714).
  void setReceivePriority(int priority) { receive_priority_ = priority; }

  /// Поток приёма получил SCHED_FIFO (после open()).
  bool receiveRealtime() const { return receive_realtime_; }

  virtual bool isOpen() const { return running_; }
  const std::string& name() const { return interface_name_; }

private:
  void receiveLoop();
  void applyReceivePriority();

  std::string interface_name_;
  int socket_{-1};
  std::atomic<bool> running_{false};
  FrameCallback callback_;
  std::thread receive_thread_;
  std::mutex send_mutex_;
  int receive_priority_{0};
  bool receive_realtime_{false};
};

}  // namespace vesc_nexus
