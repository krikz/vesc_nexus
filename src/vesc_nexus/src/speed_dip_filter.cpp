#include "vesc_nexus/speed_dip_filter.hpp"

#include <algorithm>
#include <cmath>

namespace vesc_nexus {

void SpeedDipFilter::reset() {
  count_ = 0;
  next_ = 0;
  has_time_ = false;
  holding_ = false;
}

void SpeedDipFilter::remember(double erpm, double duty) {
  history_[next_] = {erpm, duty};
  next_ = (next_ + 1) % kHistory;
  count_ = std::min(count_ + 1, kHistory);
}

SpeedDipFilter::Sample SpeedDipFilter::average() const {
  Sample sum;
  for (std::size_t i = 0; i < count_; ++i) {
    sum.erpm += history_[i].erpm;
    sum.duty += history_[i].duty;
  }
  const auto n = static_cast<double>(std::max<std::size_t>(count_, 1));
  return {sum.erpm / n, sum.duty / n};
}

bool SpeedDipFilter::sameCommand(double duty, double reference) const {
  return duty * reference > 0.0 && std::abs(duty) >= config_.duty_share * std::abs(reference);
}

double SpeedDipFilter::update(double time_s, double erpm, double commanded_duty) {
  if (config_.hold_time <= 0.0 || !std::isfinite(time_s) || !std::isfinite(erpm) || !std::isfinite(commanded_duty)) {
    reset();
    return erpm;
  }
  if (!has_time_ || time_s < last_time_s_ || time_s - last_time_s_ > config_.max_gap) reset();
  last_time_s_ = time_s;
  has_time_ = true;

  if (holding_) {
    const bool recovered = erpm * held_.erpm > 0.0 && std::abs(erpm) >= config_.recovery * std::abs(held_.erpm);
    if (!recovered && sameCommand(commanded_duty, held_.duty) && time_s - held_since_s_ < config_.hold_time) {
      return held_.erpm;
    }
    holding_ = false;
    if (!recovered) {
      // Не провал: команду убрали или колесо и правда встало. Прежняя скорость к новому движению не относится.
      count_ = 0;
      next_ = 0;
    }
  } else if (count_ >= kMinHistory) {
    const Sample before = average();
    const double speed = std::abs(before.erpm);
    const double along = before.erpm > 0.0 ? erpm : -erpm;  // замер вдоль прежнего направления
    const bool pushed = commanded_duty * before.erpm > 0.0 && sameCommand(commanded_duty, before.duty);
    if (speed >= config_.min_erpm && speed <= config_.max_erpm && along < config_.drop * speed && pushed) {
      holding_ = true;
      held_since_s_ = time_s;
      held_ = before;
      ++dips_;
      return held_.erpm;
    }
  }
  remember(erpm, commanded_duty);
  return erpm;
}

}  // namespace vesc_nexus
