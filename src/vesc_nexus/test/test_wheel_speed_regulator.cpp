// Регулятор скорости колеса (режим speed, krikz/rob_box_project#6733): арифметика и замкнутый контур на модели колеса.
//
// Модель снята с робота на полу (прогон калибровки 21.12.2026 14:57Z, 41,1 В): eRPM = K·(duty − трение),
// K ≈ 7700 eRPM на единицу duty, первый порядок 30–55 мс с запаздыванием 10–30 мс, сухое трение ≈ 0,6 % duty,
// шум eRPM ≈ 25 (СКО). Регулятор работает на 50 Гц по STATUS 50 Гц, как цикл controller_manager робота.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <random>
#include <vector>

#include "vesc_nexus/wheel_speed_regulator.hpp"

namespace {

using vesc_nexus::WheelSpeedRegulator;
using vesc_nexus::WheelSpeedRegulatorConfig;

constexpr double kPi = 3.14159265358979323846;
constexpr double kWheelRadius = 0.1143;  // м
constexpr double kGearRatio = 2.87742;
constexpr int kPolePairs = 15;
constexpr double kErpmAtFullDuty = 7700.0;  // модель, 41,1 В
constexpr double kControlPeriod = 0.02;     // с, цикл controller_manager
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

double radPerErpm() { return 2.0 * kPi / 60.0 / kPolePairs / kGearRatio; }
/// Скорость колеса при duty 1 по калибровке, рад/с.
double speedAtFullDuty() { return kErpmAtFullDuty * radPerErpm(); }
double radOf(double mps) { return mps / kWheelRadius; }
double mpsOf(double rad_s) { return rad_s * kWheelRadius; }

/// Колесо на VESC в режиме duty.
struct Plant {
  double gain{1.0};          ///< отношение настоящей скорости при duty 1 к калибровке
  double tau{0.04};          ///< с
  double delay{0.03};        ///< с
  double friction{0.006};    ///< доля duty, которую съедает трение
  double noise_erpm{0.0};    ///< СКО шума измерения
  bool blocked{false};       ///< колесо заклинено
};

struct Sample {
  double time;
  double speed;  ///< настоящая скорость колеса, рад/с
  double duty;
};

/// Замкнутый контур: модель шагом 1 мс, регулятор и STATUS — каждые 20 мс. command(t) — команда, рад/с;
/// plant_at(t) позволяет менять колесо на ходу (нагрузка).
template <typename Command, typename PlantAt>
std::vector<Sample> run(WheelSpeedRegulator& regulator, Command command, PlantAt plant_at, double duration,
                        unsigned seed = 1) {
  constexpr double kStep = 0.001;
  std::mt19937 random(seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  const Plant first = plant_at(0.0);
  std::deque<double> pipeline(static_cast<std::size_t>(first.delay / kStep) + 1, 0.0);
  double erpm = 0.0;
  double measured = 0.0;
  double duty = 0.0;
  std::vector<Sample> samples;
  const int steps = static_cast<int>(duration / kStep);
  samples.reserve(static_cast<std::size_t>(steps));
  for (int i = 0; i < steps; ++i) {
    const double now = i * kStep;
    const Plant plant = plant_at(now);
    if (i % 20 == 10) {  // STATUS приходит между циклами регулятора, eRPM — целое
      const double sample = std::abs(erpm) > 1.0 ? erpm + plant.noise_erpm * noise(random) : 0.0;
      measured = std::round(sample) * radPerErpm();
    }
    if (i % 20 == 0) duty = regulator.update(command(now), measured, speedAtFullDuty(), kControlPeriod);
    pipeline.push_back(duty);
    const double delayed = pipeline.front();
    pipeline.pop_front();
    const double effective = std::copysign(std::max(std::abs(delayed) - plant.friction, 0.0), delayed);
    const double target_erpm = plant.blocked ? 0.0 : kErpmAtFullDuty * plant.gain * effective;
    erpm += (target_erpm - erpm) * kStep / plant.tau;
    samples.push_back({now, erpm * radPerErpm(), duty});
  }
  return samples;
}

template <typename Command>
std::vector<Sample> run(WheelSpeedRegulator& regulator, Command command, const Plant& plant, double duration,
                        unsigned seed = 1) {
  return run(regulator, command, [plant](double) { return plant; }, duration, seed);
}

double meanSpeed(const std::vector<Sample>& samples, double from, double to) {
  double sum = 0.0;
  int count = 0;
  for (const auto& sample : samples) {
    if (sample.time >= from && sample.time < to) {
      sum += sample.speed;
      ++count;
    }
  }
  return count > 0 ? sum / count : kNan;
}

double peakSpeed(const std::vector<Sample>& samples, double from, double to) {
  double peak = 0.0;
  for (const auto& sample : samples) {
    if (sample.time >= from && sample.time < to) peak = std::max(peak, std::abs(sample.speed));
  }
  return peak;
}

double spreadOfSpeed(const std::vector<Sample>& samples, double from, double to) {
  const double mean = meanSpeed(samples, from, to);
  double sum = 0.0;
  int count = 0;
  for (const auto& sample : samples) {
    if (sample.time >= from && sample.time < to) {
      sum += (sample.speed - mean) * (sample.speed - mean);
      ++count;
    }
  }
  return count > 0 ? std::sqrt(sum / count) : kNan;
}

// ─── Арифметика ─────────────────────────────────────────────────────────────

TEST(WheelSpeedRegulator, ZeroCommandIsZeroDutyAndForgetsTheCorrection) {
  WheelSpeedRegulator regulator;
  for (int i = 0; i < 200; ++i) regulator.update(1.0, 0.0, 10.0, kControlPeriod);  // колесо стоит: интеграл растёт
  ASSERT_GT(regulator.integral(), 0.0);

  EXPECT_DOUBLE_EQ(regulator.update(0.0, 0.5, 10.0, kControlPeriod), 0.0);
  EXPECT_DOUBLE_EQ(regulator.integral(), 0.0);
  EXPECT_DOUBLE_EQ(regulator.expected(), 0.0);
  EXPECT_FALSE(regulator.saturated());
}

TEST(WheelSpeedRegulator, NotANumberCommandIsZeroDuty) {
  WheelSpeedRegulator regulator;
  EXPECT_DOUBLE_EQ(regulator.update(kNan, 0.0, 10.0, kControlPeriod), 0.0);
  EXPECT_DOUBLE_EQ(regulator.update(std::numeric_limits<double>::infinity(), 0.0, 10.0, kControlPeriod), 0.0);
}

TEST(WheelSpeedRegulator, BadCalibrationIsZeroDuty) {
  WheelSpeedRegulator regulator;
  EXPECT_DOUBLE_EQ(regulator.update(1.0, 0.0, 0.0, kControlPeriod), 0.0);
  EXPECT_DOUBLE_EQ(regulator.update(1.0, 0.0, -5.0, kControlPeriod), 0.0);
  EXPECT_DOUBLE_EQ(regulator.update(1.0, 0.0, kNan, kControlPeriod), 0.0);
}

// Колесо идёт ровно по ожидаемому отклику — на шину уходит одна калибровка, без добавок (прежний min_duty
// прибавлял 5 % duty к любой команде: команда 0,025 м/с давала 0,11 м/с).
TEST(WheelSpeedRegulator, WheelOnTheExpectedResponseGetsCalibrationOnly) {
  WheelSpeedRegulatorConfig config;
  WheelSpeedRegulator regulator(config);
  const double target = radOf(0.025);
  const double approach = 1.0 - std::exp(-kControlPeriod / config.response_time);
  double wheel = 0.0;
  for (int i = 0; i < 100; ++i) {
    const double duty = regulator.update(target, wheel, speedAtFullDuty(), kControlPeriod);
    ASSERT_NEAR(duty, target / speedAtFullDuty(), 1e-12) << "шаг " << i;
    wheel += (target - wheel) * approach;  // колесо разгоняется ровно так, как регулятор от него ждёт
  }
  EXPECT_NEAR(regulator.expected(), target, target * 1e-6);
  EXPECT_NEAR(regulator.integral(), 0.0, 1e-12);
}

TEST(WheelSpeedRegulator, LowerBatteryVoltageRaisesDuty) {
  WheelSpeedRegulator at_41v;
  WheelSpeedRegulator at_33v;
  const double target = radOf(0.2);
  const double full = at_41v.update(target, 0.0, speedAtFullDuty(), 0.0);
  const double low = at_33v.update(target, 0.0, speedAtFullDuty() * 33.0 / 41.0, 0.0);
  EXPECT_NEAR(low / full, 41.0 / 33.0, 1e-9);
}

TEST(WheelSpeedRegulator, DutyNeverOpposesTheCommand) {
  WheelSpeedRegulator forward;
  WheelSpeedRegulator backward;
  for (int i = 0; i < 300; ++i) {
    // Колесо крутится втрое быстрее команды (робота толкают, спуск): duty падает до нуля, но знак не меняет.
    EXPECT_GE(forward.update(1.0, 3.0, 10.0, kControlPeriod), 0.0);
    EXPECT_LE(backward.update(-1.0, -3.0, 10.0, kControlPeriod), 0.0);
  }
  EXPECT_FALSE(forward.saturated());  // «убавить» у потолка — не застрявшее колесо
}

TEST(WheelSpeedRegulator, BlockedWheelGetsABoundedCorrection) {
  WheelSpeedRegulatorConfig config;
  WheelSpeedRegulator regulator(config);
  const double target = radOf(0.1);
  const double feedforward = target / speedAtFullDuty();
  double duty = 0.0;
  for (int i = 0; i < 1500; ++i) duty = regulator.update(target, 0.0, speedAtFullDuty(), kControlPeriod);  // 30 с

  EXPECT_DOUBLE_EQ(regulator.integral(), config.integral_limit);
  EXPECT_TRUE(regulator.saturated());
  // Потолок: калибровка + kp·ошибка (колесо стоит — ошибка равна самой прямой связи) + потолок интеграла.
  EXPECT_NEAR(duty, feedforward * (1.0 + config.kp) + config.integral_limit, 1e-9);
}

TEST(WheelSpeedRegulator, NoIntegralWindupAtTheDutyLimit) {
  WheelSpeedRegulatorConfig config;
  config.integral_limit = 0.5;
  WheelSpeedRegulator regulator(config);
  const double beyond = speedAtFullDuty() * 1.2;  // быстрее, чем колесо может вообще
  double duty = 0.0;
  for (int i = 0; i < 500; ++i) duty = regulator.update(beyond, speedAtFullDuty(), speedAtFullDuty(), kControlPeriod);
  EXPECT_DOUBLE_EQ(duty, 1.0);
  EXPECT_DOUBLE_EQ(regulator.integral(), 0.0);  // выход и так в пределе: копить нечего
}

TEST(WheelSpeedRegulator, ReversalDropsTheCorrection) {
  WheelSpeedRegulator regulator;
  for (int i = 0; i < 200; ++i) regulator.update(1.0, 0.5, 10.0, kControlPeriod);
  ASSERT_GT(regulator.integral(), 0.01);

  const double duty = regulator.update(-1.0, 0.5, 10.0, kControlPeriod);
  EXPECT_LE(duty, 0.0);
  EXPECT_LT(std::abs(regulator.integral()), 0.01);  // прежние +0,05 не переехали в движение назад
}

TEST(WheelSpeedRegulator, OddTimeStepsDoNotBreakIt) {
  WheelSpeedRegulatorConfig config;
  WheelSpeedRegulator regulator(config);
  for (const double dt : {kNan, -1.0, 0.0, 1e9, std::numeric_limits<double>::infinity()}) {
    const double duty = regulator.update(1.0, 0.0, 10.0, dt);
    EXPECT_TRUE(std::isfinite(duty)) << "dt=" << dt;
    EXPECT_GE(duty, 0.0);
    EXPECT_LE(duty, 1.0);
    EXPECT_LE(std::abs(regulator.integral()), config.integral_limit);
  }
}

TEST(WheelSpeedRegulator, NotANumberMeasurementMeansNoCorrection) {
  WheelSpeedRegulator regulator;
  for (int i = 0; i < 100; ++i) {
    EXPECT_NEAR(regulator.update(1.0, kNan, 10.0, kControlPeriod), 0.1, 1e-12);
  }
  EXPECT_DOUBLE_EQ(regulator.integral(), 0.0);
}

// ─── Замкнутый контур на модели колеса ──────────────────────────────────────

// Главное требование #6733: робот едет с заказанной скоростью. Открытый контур на той же модели даёт −51 % на
// 0,025 м/с (трение съедает половину duty), прежний min_duty — +340 %.
TEST(WheelSpeedRegulatorLoop, HoldsTheCommandedSpeedFromCreepToCruise) {
  for (const double mps : {0.025, 0.05, 0.1, 0.2, 0.4, -0.025, -0.1, -0.4}) {
    WheelSpeedRegulator regulator;
    const auto samples = run(regulator, [mps](double) { return radOf(mps); }, Plant{}, 4.0);
    EXPECT_NEAR(mpsOf(meanSpeed(samples, 2.0, 4.0)), mps, std::abs(mps) * 0.02) << "команда " << mps << " м/с";
    EXPECT_FALSE(regulator.saturated()) << "команда " << mps << " м/с";
  }
}

TEST(WheelSpeedRegulatorLoop, OpenLoopOnTheSameWheelIsFarOff) {
  WheelSpeedRegulatorConfig open_loop;
  open_loop.kp = 0.0;
  open_loop.ki = 0.0;
  WheelSpeedRegulator regulator(open_loop);
  const auto samples = run(regulator, [](double) { return radOf(0.025); }, Plant{}, 4.0);
  EXPECT_LT(mpsOf(meanSpeed(samples, 2.0, 4.0)), 0.025 * 0.6);  // без поправки трение съедает половину
}

TEST(WheelSpeedRegulatorLoop, StartsWithoutOvershoot) {
  for (const double mps : {0.1, 0.2, 0.4}) {
    WheelSpeedRegulator regulator;
    const auto samples = run(regulator, [mps](double) { return radOf(mps); }, Plant{}, 3.0);
    EXPECT_LT(mpsOf(peakSpeed(samples, 0.0, 3.0)), mps * 1.06) << "команда " << mps << " м/с";
    // И не тянет: через 0,3 с скорость уже в 10 % от команды.
    EXPECT_NEAR(mpsOf(meanSpeed(samples, 0.3, 0.5)), mps, mps * 0.10) << "команда " << mps << " м/с";
  }
}

// Колёса одной стороны под нагрузкой расходятся на 20–27 % при равном duty, батарея 33–42 В: калибровка неточна.
TEST(WheelSpeedRegulatorLoop, CalibrationErrorIsCorrected) {
  for (const double gain : {0.75, 0.9, 1.1, 1.25}) {
    Plant plant;
    plant.gain = gain;
    WheelSpeedRegulator regulator;
    const auto samples = run(regulator, [](double) { return radOf(0.2); }, plant, 5.0);
    EXPECT_NEAR(mpsOf(meanSpeed(samples, 3.0, 5.0)), 0.2, 0.2 * 0.02) << "колесо " << gain << " от калибровки";
  }
}

// Разворот на месте нагружает колёса: на том же duty скорость падает. Регулятор возвращает её за секунду.
TEST(WheelSpeedRegulatorLoop, RecoversFromALoadStep) {
  WheelSpeedRegulator regulator;
  const auto plant_at = [](double now) {
    Plant plant;
    if (now >= 2.0) plant.friction = 0.026;  // +2 % duty нагрузки
    return plant;
  };
  const auto samples = run(regulator, [](double) { return radOf(0.1); }, plant_at, 5.0);
  EXPECT_NEAR(mpsOf(meanSpeed(samples, 1.0, 2.0)), 0.1, 0.1 * 0.02);
  EXPECT_LT(mpsOf(meanSpeed(samples, 2.05, 2.15)), 0.1 * 0.85);  // нагрузка действительно просадила скорость
  EXPECT_NEAR(mpsOf(meanSpeed(samples, 3.0, 5.0)), 0.1, 0.1 * 0.02);
}

TEST(WheelSpeedRegulatorLoop, MeasurementNoiseDoesNotShakeTheWheel) {
  Plant plant;
  plant.noise_erpm = 25.0;
  for (const double mps : {0.05, 0.1, 0.2}) {
    WheelSpeedRegulator regulator;
    const auto samples = run(regulator, [mps](double) { return radOf(mps); }, plant, 6.0);
    EXPECT_NEAR(mpsOf(meanSpeed(samples, 2.0, 6.0)), mps, mps * 0.03) << "команда " << mps << " м/с";
    // Шум замера — 25 eRPM (0,007 м/с); колесо от него ходит много меньше.
    EXPECT_LT(mpsOf(spreadOfSpeed(samples, 2.0, 6.0)), 0.002) << "команда " << mps << " м/с";
  }
}

// Запас устойчивости: колесо быстрее и медленнее модели, запаздывание до 0,1 с, калибровка ±25–50 %.
TEST(WheelSpeedRegulatorLoop, StaysStableOnAWideRangeOfWheels) {
  for (const double gain : {0.7, 1.0, 1.5}) {
    for (const double tau : {0.02, 0.04, 0.08, 0.15}) {
      for (const double delay : {0.01, 0.03, 0.06, 0.10}) {
        Plant plant;
        plant.gain = gain;
        plant.tau = tau;
        plant.delay = delay;
        plant.noise_erpm = 25.0;
        WheelSpeedRegulator regulator;
        const auto samples = run(regulator, [](double) { return radOf(0.1); }, plant, 6.0);
        const double mean = mpsOf(meanSpeed(samples, 3.0, 6.0));
        const double spread = mpsOf(spreadOfSpeed(samples, 3.0, 6.0));
        EXPECT_NEAR(mean, 0.1, 0.1 * 0.03) << "gain=" << gain << " tau=" << tau << " delay=" << delay;
        EXPECT_LT(spread, 0.1 * 0.05) << "gain=" << gain << " tau=" << tau << " delay=" << delay;
      }
    }
  }
}

TEST(WheelSpeedRegulatorLoop, BlockedWheelIsReportedAndDutyStaysBounded) {
  Plant plant;
  plant.blocked = true;
  WheelSpeedRegulatorConfig config;
  WheelSpeedRegulator regulator(config);
  const double target = radOf(0.1);
  const auto samples = run(regulator, [target](double) { return target; }, plant, 5.0);
  EXPECT_TRUE(regulator.saturated());
  const double ceiling = target / speedAtFullDuty() * (1.0 + config.kp) + config.integral_limit;
  for (const auto& sample : samples) EXPECT_LE(sample.duty, ceiling + 1e-9);
}

// Стоп и новый старт: поправка прошлого движения не переезжает, колесо не дёргается.
TEST(WheelSpeedRegulatorLoop, StopAndGoStartsClean) {
  Plant plant;
  plant.friction = 0.02;  // тугое колесо: интеграл к концу первого движения заметный
  WheelSpeedRegulator regulator;
  const auto command = [](double now) { return (now < 2.0 || now >= 3.0) ? radOf(0.1) : 0.0; };
  const auto samples = run(regulator, command, plant, 6.0);
  EXPECT_NEAR(mpsOf(meanSpeed(samples, 1.0, 2.0)), 0.1, 0.1 * 0.03);
  EXPECT_LT(mpsOf(peakSpeed(samples, 2.5, 3.0)), 0.002);  // стоит
  EXPECT_LT(mpsOf(peakSpeed(samples, 3.0, 6.0)), 0.1 * 1.06);
  EXPECT_NEAR(mpsOf(meanSpeed(samples, 4.5, 6.0)), 0.1, 0.1 * 0.03);
}

// Смена направления без остановки (качание руля): колесо идёт за командой в обе стороны.
TEST(WheelSpeedRegulatorLoop, FollowsADirectReversal) {
  WheelSpeedRegulator regulator;
  const auto command = [](double now) { return now < 2.0 ? radOf(0.2) : radOf(-0.2); };
  const auto samples = run(regulator, command, Plant{}, 5.0);
  EXPECT_NEAR(mpsOf(meanSpeed(samples, 1.0, 2.0)), 0.2, 0.2 * 0.02);
  EXPECT_NEAR(mpsOf(meanSpeed(samples, 3.5, 5.0)), -0.2, 0.2 * 0.02);
  EXPECT_LT(mpsOf(peakSpeed(samples, 2.0, 5.0)), 0.2 * 1.06);
}

}  // namespace
