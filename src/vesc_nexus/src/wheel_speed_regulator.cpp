#include "vesc_nexus/wheel_speed_regulator.hpp"

#include <algorithm>
#include <cmath>

namespace vesc_nexus {
namespace {

/// Шаг длиннее этого (цикл встал, пауза) интегрируется как этот: один длинный шаг не должен выбить интеграл.
constexpr double kMaxStep = 0.1;  // с

}  // namespace

void WheelSpeedRegulator::reset() {
  integral_ = 0.0;
  expected_ = 0.0;
  direction_ = 0;
  saturated_ = false;
}

double WheelSpeedRegulator::update(double target, double measured, double speed_at_full_duty, double dt) {
  if (!std::isfinite(target) || target == 0.0 || !std::isfinite(speed_at_full_duty) || speed_at_full_duty <= 0.0) {
    reset();
    return 0.0;
  }
  const double step = std::isfinite(dt) ? std::clamp(dt, 0.0, kMaxStep) : 0.0;
  const int direction = target > 0.0 ? 1 : -1;

  if (direction != direction_) {
    // Тронулись или сменили направление: прежняя поправка относилась к другому движению, а ожидаемая скорость
    // отсчитывается от того, что колесо делает сейчас (с места — ноль, на выбеге — его скорость).
    integral_ = 0.0;
    saturated_ = false;
    expected_ = std::isfinite(measured) ? measured : 0.0;
    direction_ = direction;
  }

  // Замер отвечает на команды прошлых шагов, поэтому сравнивается с ожидаемой скоростью до учёта нынешней команды;
  // ожидаемая продвигается в конце шага.
  const double feedforward = target / speed_at_full_duty;
  const double error = std::isfinite(measured) ? (expected_ - measured) / speed_at_full_duty : 0.0;

  const double limit = std::max(0.0, config_.integral_limit);
  const double integral = std::clamp(integral_ + config_.ki * error * step, -limit, limit);
  const double raw = feedforward + config_.kp * error + integral;

  // Знак duty — только как у команды.
  const double max_duty = std::clamp(config_.max_duty, 0.0, 1.0);
  const double low = direction > 0 ? 0.0 : -max_duty;
  const double high = direction > 0 ? max_duty : 0.0;
  const double duty = std::clamp(raw, low, high);

  // Выход упёрся в предел, и ошибка тянет дальше в него — интеграл не копится (иначе потом долго разматывался бы).
  const bool pushing_into_limit = (raw > high && error > 0.0) || (raw < low && error < 0.0);
  if (!pushing_into_limit) integral_ = integral;

  // Поправка «добавить» у потолка: колесо медленнее команды, и регулятору больше нечего дать.
  saturated_ = limit > 0.0 && integral_ * direction >= limit * (1.0 - 1e-9);

  if (config_.response_time > 0.0) {
    expected_ += (target - expected_) * (1.0 - std::exp(-step / config_.response_time));
  } else {
    expected_ = target;
  }
  return duty;
}

}  // namespace vesc_nexus
