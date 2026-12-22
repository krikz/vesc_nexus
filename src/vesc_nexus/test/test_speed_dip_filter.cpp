// Фильтр ложных провалов eRPM (krikz/rob_box_project#6750): запись колеса Rob Box и придуманные случаи.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "vesc_nexus/speed_dip_filter.hpp"

namespace {

using vesc_nexus::SpeedDipFilter;
using vesc_nexus::SpeedDipFilterConfig;

constexpr double kStatusPeriod = 0.02;  // с, STATUS 50 Гц
constexpr double kDuty = 0.028;
constexpr double kCruise = 185.0;  // eRPM ≈ 0,05 м/с у Rob Box

struct Sample {
  int ms;
  int erpm;
  int duty_e5;  // duty × 100000, как в кадре SET_DUTY
};

// Rob Box, 22.12.2026, на весу: правое заднее колесо (VESC 124) при цели 185 eRPM, candump can0. За 2,2 с пять ложных
// провалов до 19–54 eRPM. Тахометр (STATUS_5) за то же время — 186 ± 4 eRPM: колесо крутилось ровно.
constexpr double kTachometerErpm = 186.0;
const std::vector<Sample> kRightRear = {
  {0, 196, 2901}, {20, 214, 2865}, {41, 213, 2820}, {61, 38, 2799}, {82, 77, 2835}, {103, 107, 2835},
  {123, 117, 2835}, {143, 133, 2835}, {164, 156, 2835}, {184, 177, 2835}, {205, 184, 2858}, {225, 172, 2850},
  {246, 174, 2875}, {266, 175, 2881}, {287, 177, 2888}, {307, 176, 2891}, {328, 214, 2900}, {348, 212, 2828},
  {368, 195, 2809}, {389, 190, 2824}, {410, 189, 2826}, {430, 174, 2824}, {450, 174, 2852}, {471, 173, 2861},
  {491, 195, 2872}, {512, 196, 2835}, {533, 192, 2828}, {553, 192, 2818}, {574, 191, 2812}, {594, 177, 2809},
  {615, 174, 2833}, {635, 190, 2845}, {656, 208, 2821}, {676, 204, 2779}, {697, 204, 2770}, {718, 203, 2755},
  {738, 191, 2742}, {759, 34, 2753}, {779, 68, 2761}, {799, 95, 2761}, {820, 138, 2761}, {840, 152, 2761},
  {861, 167, 2761}, {881, 173, 2761}, {902, 176, 2786}, {922, 159, 2789}, {943, 159, 2831}, {963, 177, 2852},
  {984, 199, 2834}, {1004, 197, 2795}, {1024, 200, 2788}, {1045, 200, 2773}, {1065, 184, 2761}, {1086, 48, 2783},
  {1106, 80, 2781}, {1127, 109, 2781}, {1147, 139, 2781}, {1168, 151, 2781}, {1188, 170, 2781}, {1209, 177, 2812},
  {1229, 170, 2804}, {1249, 164, 2824}, {1270, 165, 2848}, {1290, 188, 2863}, {1311, 193, 2831}, {1331, 191, 2818},
  {1352, 209, 2816}, {1372, 210, 2811}, {1393, 19, 2769}, {1413, 59, 2748}, {1434, 89, 2787}, {1454, 119, 2787},
  {1475, 136, 2787}, {1495, 148, 2787}, {1516, 173, 2787}, {1536, 179, 2812}, {1557, 166, 2809}, {1577, 167, 2840},
  {1598, 180, 2853}, {1618, 193, 2834}, {1639, 191, 2811}, {1659, 199, 2809}, {1679, 201, 2788}, {1700, 201, 2773},
  {1720, 54, 2760}, {1741, 86, 2781}, {1761, 109, 2781}, {1782, 136, 2781}, {1802, 149, 2781}, {1823, 160, 2781},
  {1843, 166, 2781}, {1864, 170, 2781}, {1884, 170, 2812}, {1905, 171, 2824}, {1925, 171, 2833}, {1946, 196, 2844},
  {1966, 193, 2803}, {1987, 189, 2801}, {2007, 189, 2803}, {2027, 188, 2800}, {2048, 177, 2799}, {2068, 177, 2819},
  {2089, 177, 2826}, {2109, 188, 2832}, {2130, 189, 2815}, {2150, 184, 2811}, {2171, 183, 2818}, {2191, 183, 2821},
};

/// Гоняет фильтр по замерам с шагом STATUS.
class Wheel {
public:
  explicit Wheel(const SpeedDipFilterConfig& config = {}) : filter(config) {}

  double status(double erpm, double duty, double dt = kStatusPeriod) {
    time_s_ += dt;
    return filter.update(time_s_, erpm, duty);
  }
  /// Ровный ход: seconds секунд с постоянной скоростью.
  void cruise(double erpm, double duty, double seconds = 0.2) {
    for (int i = 0; i < static_cast<int>(std::lround(seconds / kStatusPeriod)); ++i) {
      EXPECT_DOUBLE_EQ(status(erpm, duty), erpm);
    }
  }

  SpeedDipFilter filter;

private:
  double time_s_{1000.0};
};

double meanOverTime(const std::vector<double>& values) {
  double area = 0.0;
  for (std::size_t i = 1; i < values.size(); ++i) {
    area += 0.5 * (values[i] + values[i - 1]) * (kRightRear[i].ms - kRightRear[i - 1].ms);
  }
  return area / (kRightRear.back().ms - kRightRear.front().ms);
}

TEST(SpeedDipFilter, RecordedDipsDisappearAndTheMeanMatchesTheTachometer) {
  SpeedDipFilter filter;
  std::vector<double> raw;
  std::vector<double> filtered;
  for (const auto& sample : kRightRear) {
    raw.push_back(sample.erpm);
    filtered.push_back(filter.update(sample.ms / 1000.0, sample.erpm, sample.duty_e5 / 100000.0));
  }
  EXPECT_EQ(filter.dips(), 5u);
  EXPECT_FALSE(filter.holding());

  EXPECT_LT(*std::min_element(raw.begin(), raw.end()), 20.0);
  EXPECT_GT(*std::min_element(filtered.begin(), filtered.end()), 0.8 * kTachometerErpm);
  EXPECT_LT(meanOverTime(raw), 0.9 * kTachometerErpm) << "STATUS занижает скорость на 12 %";
  EXPECT_NEAR(meanOverTime(filtered), kTachometerErpm, 0.04 * kTachometerErpm);
}

TEST(SpeedDipFilter, SteadyWheelPassesThroughUnchanged) {
  Wheel wheel;
  // Обычный разброс оценки у исправного колеса: ±15 %.
  for (int i = 0; i < 200; ++i) {
    const double erpm = kCruise * (1.0 + 0.15 * std::sin(0.7 * i));
    EXPECT_DOUBLE_EQ(wheel.status(erpm, kDuty), erpm) << i;
  }
  EXPECT_EQ(wheel.filter.dips(), 0u);
}

TEST(SpeedDipFilter, DipReturnsTheMeanBeforeItUntilTheEstimateRecovers) {
  for (const double sign : {1.0, -1.0}) {
    Wheel wheel;
    wheel.cruise(sign * kCruise, sign * kDuty);
    for (const double fraction : {0.1, 0.35, 0.6, 0.8}) {
      EXPECT_DOUBLE_EQ(wheel.status(sign * fraction * kCruise, sign * kDuty), sign * kCruise) << fraction;
      EXPECT_TRUE(wheel.filter.holding());
    }
    EXPECT_DOUBLE_EQ(wheel.status(sign * 0.9 * kCruise, sign * kDuty), sign * 0.9 * kCruise);
    EXPECT_FALSE(wheel.filter.holding());
    // Следующий провал ловится сразу: прежние замеры провал не стёр.
    EXPECT_GT(std::abs(wheel.status(sign * 0.2 * kCruise, sign * kDuty)), 0.9 * kCruise);
    EXPECT_EQ(wheel.filter.dips(), 2u);
  }
}

TEST(SpeedDipFilter, BlockedWheelIsReportedAfterTheHoldTime) {
  Wheel wheel;
  wheel.cruise(kCruise, kDuty);
  const double hold = wheel.filter.config().hold_time;
  double held_for = 0.0;
  while (wheel.status(0.0, kDuty) != 0.0) {
    held_for += kStatusPeriod;
    ASSERT_LT(held_for, 1.0);
  }
  EXPECT_NEAR(held_for, hold, kStatusPeriod + 1e-9);
  // Дальше — только замеры: стоит значит стоит.
  wheel.cruise(0.0, kDuty, 1.0);
  EXPECT_EQ(wheel.filter.dips(), 1u);
}

TEST(SpeedDipFilter, BrakingByCommandIsNotADip) {
  // Стоп: команда ноль.
  Wheel stop;
  stop.cruise(kCruise, kDuty);
  EXPECT_DOUBLE_EQ(stop.status(0.3 * kCruise, 0.0), 0.3 * kCruise);
  EXPECT_FALSE(stop.filter.holding());

  // Команду сбавили вдвое: колесо замедлилось само собой.
  Wheel slower;
  slower.cruise(2.0 * kCruise, 2.0 * kDuty);
  EXPECT_DOUBLE_EQ(slower.status(1.1 * kCruise, kDuty), 1.1 * kCruise);
  EXPECT_FALSE(slower.filter.holding());

  // Реверс.
  Wheel reverse;
  reverse.cruise(kCruise, kDuty);
  EXPECT_DOUBLE_EQ(reverse.status(0.2 * kCruise, -kDuty), 0.2 * kCruise);
  EXPECT_DOUBLE_EQ(reverse.status(-0.5 * kCruise, -kDuty), -0.5 * kCruise);
  EXPECT_EQ(stop.filter.dips() + slower.filter.dips() + reverse.filter.dips(), 0u);
}

TEST(SpeedDipFilter, CommandRemovedDuringTheDipEndsTheHoldAtOnce) {
  for (const double duty : {0.0, 0.5 * kDuty, -kDuty}) {
    Wheel wheel;
    wheel.cruise(kCruise, kDuty);
    EXPECT_DOUBLE_EQ(wheel.status(0.2 * kCruise, kDuty), kCruise);
    EXPECT_DOUBLE_EQ(wheel.status(0.3 * kCruise, duty), 0.3 * kCruise) << "duty " << duty;
    EXPECT_FALSE(wheel.filter.holding());
  }
}

TEST(SpeedDipFilter, OnlyTheSpeedsWhereDipsHappenAreFiltered) {
  // Быстро: падение оценки — правда (мотор проскакивает опоздавший датчик).
  Wheel fast;
  fast.cruise(1000.0, 0.13);
  EXPECT_DOUBLE_EQ(fast.status(300.0, 0.13), 300.0);
  // Почти стоит: держать нечего.
  Wheel slow;
  slow.cruise(40.0, 0.008);
  EXPECT_DOUBLE_EQ(slow.status(0.0, 0.008), 0.0);
  EXPECT_EQ(fast.filter.dips() + slow.filter.dips(), 0u);
}

TEST(SpeedDipFilter, OneSampleIsNotEnoughToJudge) {
  Wheel wheel;
  EXPECT_DOUBLE_EQ(wheel.status(kCruise, kDuty), kCruise);
  EXPECT_DOUBLE_EQ(wheel.status(0.1 * kCruise, kDuty), 0.1 * kCruise);
  EXPECT_EQ(wheel.filter.dips(), 0u);
}

TEST(SpeedDipFilter, SpeedBeforeAPauseInStatusesIsForgotten) {
  Wheel wheel;
  wheel.cruise(kCruise, kDuty);
  EXPECT_DOUBLE_EQ(wheel.status(0.1 * kCruise, kDuty, 0.15), 0.1 * kCruise);
  EXPECT_FALSE(wheel.filter.holding());

  // Пауза посреди провала — то же самое.
  Wheel held;
  held.cruise(kCruise, kDuty);
  EXPECT_DOUBLE_EQ(held.status(0.1 * kCruise, kDuty), kCruise);
  EXPECT_DOUBLE_EQ(held.status(0.1 * kCruise, kDuty, 0.15), 0.1 * kCruise);
}

TEST(SpeedDipFilter, ZeroHoldTimeIsOff) {
  SpeedDipFilterConfig config;
  config.hold_time = 0.0;
  Wheel wheel(config);
  wheel.cruise(kCruise, kDuty);
  EXPECT_DOUBLE_EQ(wheel.status(0.1 * kCruise, kDuty), 0.1 * kCruise);
  EXPECT_FALSE(wheel.filter.holding());
  EXPECT_EQ(wheel.filter.dips(), 0u);
}

TEST(SpeedDipFilter, NonFiniteInputNeverHolds) {
  Wheel wheel;
  wheel.cruise(kCruise, kDuty);
  EXPECT_TRUE(std::isnan(wheel.status(std::numeric_limits<double>::quiet_NaN(), kDuty)));
  EXPECT_DOUBLE_EQ(wheel.status(0.1 * kCruise, kDuty), 0.1 * kCruise) << "после негодного замера история новая";
  EXPECT_EQ(wheel.filter.dips(), 0u);
}

}  // namespace
