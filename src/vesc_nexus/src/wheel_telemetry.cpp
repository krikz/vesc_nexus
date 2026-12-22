#include "vesc_nexus/wheel_telemetry.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>

namespace vesc_nexus {
namespace {

/// Шаг длиннее этого (цикл встал) засчитывается как этот: одна пауза не делает «минуту хода».
constexpr double kMaxStep = 0.1;  // с

}  // namespace

WheelTelemetry::WheelTelemetry(std::vector<std::string> labels, double period, double min_moving)
    : labels_(std::move(labels)),
      period_(std::isfinite(period) ? period : 0.0),
      min_moving_(std::isfinite(min_moving) ? std::max(0.0, min_moving) : 1.0),
      wheels_(labels_.size()) {}

double WheelTelemetry::step(double dt) { return std::isfinite(dt) ? std::clamp(dt, 0.0, kMaxStep) : 0.0; }

void WheelTelemetry::reset() {
  window_s_ = 0.0;
  moving_s_ = 0.0;
  battery_min_ = 0.0;
  moving_this_cycle_ = false;
  std::fill(wheels_.begin(), wheels_.end(), Wheel{});
}

void WheelTelemetry::add(std::size_t i, double dt, double speed, double current, double duty, double correction,
                         bool saturated, bool moving) {
  if (!enabled() || i >= wheels_.size() || !moving || step(dt) <= 0.0) return;
  if (!std::isfinite(speed) || !std::isfinite(current) || !std::isfinite(duty)) return;
  auto& wheel = wheels_[i];
  const double direction = speed < 0.0 ? -1.0 : 1.0;
  wheel.cycles += 1.0;
  wheel.speed_sum += std::abs(speed);
  wheel.speed_max = std::max(wheel.speed_max, std::abs(speed));
  wheel.current_sum += current * direction;
  wheel.current_peak = std::max(wheel.current_peak, std::abs(current));
  wheel.duty_sum += std::abs(duty);
  if (std::isfinite(correction)) {
    wheel.correction_sum += correction;
    wheel.correction_cycles += 1.0;
    if (saturated) wheel.saturated_cycles += 1.0;
  }
  moving_this_cycle_ = true;
}

void WheelTelemetry::addDips(std::size_t i, std::uint64_t count) {
  if (!enabled() || i >= wheels_.size()) return;
  wheels_[i].dips = wheels_[i].dips.value_or(0) + count;
}

void WheelTelemetry::addBattery(double volts) {
  if (!enabled() || !std::isfinite(volts) || volts <= 0.0) return;
  battery_min_ = battery_min_ > 0.0 ? std::min(battery_min_, volts) : volts;
}

std::optional<std::string> WheelTelemetry::tick(double dt) {
  if (!enabled()) return std::nullopt;
  const double s = step(dt);
  if (moving_this_cycle_) moving_s_ += s;
  moving_this_cycle_ = false;
  window_s_ += s;
  if (window_s_ + 1e-9 < period_) return std::nullopt;

  std::optional<std::string> line;
  if (moving_s_ > 0.0 && moving_s_ + 1e-9 >= min_moving_) {
    std::string out = "wheel_telemetry";
    char buffer[256];
    std::snprintf(buffer, sizeof(buffer), " window_s=%.1f moving_s=%.1f", window_s_, moving_s_);
    out += buffer;
    if (battery_min_ > 0.0) {
      std::snprintf(buffer, sizeof(buffer), " vbat=%.1f", battery_min_);
      out += buffer;
    }
    for (std::size_t i = 0; i < wheels_.size(); ++i) {
      const auto& wheel = wheels_[i];
      if (wheel.cycles <= 0.0) continue;
      const char* label = labels_[i].c_str();
      std::snprintf(buffer, sizeof(buffer), " %s_w=%.3f %s_wmax=%.3f %s_i=%.2f %s_ipk=%.2f %s_duty=%.3f", label,
                    wheel.speed_sum / wheel.cycles, label, wheel.speed_max, label, wheel.current_sum / wheel.cycles,
                    label, wheel.current_peak, label, wheel.duty_sum / wheel.cycles);
      out += buffer;
      if (wheel.correction_cycles > 0.0) {
        std::snprintf(buffer, sizeof(buffer), " %s_corr=%+.4f %s_sat=%.2f", label,
                      wheel.correction_sum / wheel.correction_cycles, label,
                      wheel.saturated_cycles / wheel.correction_cycles);
        out += buffer;
      }
      if (wheel.dips) out += " " + labels_[i] + "_dips=" + std::to_string(*wheel.dips);
    }
    line = std::move(out);
  }
  reset();
  return line;
}

}  // namespace vesc_nexus
