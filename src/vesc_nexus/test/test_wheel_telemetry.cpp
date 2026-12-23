// Сводка колёс в журнал (krikz/rob_box_project#4283): окно, «только на ходу», формат logfmt.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "vesc_nexus/wheel_telemetry.hpp"

namespace {

using vesc_nexus::WheelTelemetry;

constexpr double kDt = 0.02;  // цикл controller_manager, 50 Гц
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

/// logfmt «ключ=значение» → словарь (первое слово — имя строки).
std::map<std::string, std::string> fields(const std::string& line) {
  std::map<std::string, std::string> out;
  std::istringstream stream(line);
  std::string token;
  stream >> token;
  out["_name"] = token;
  while (stream >> token) {
    const auto eq = token.find('=');
    out[token.substr(0, eq)] = token.substr(eq + 1);
  }
  return out;
}

/// Прогнать seconds секунд: каждое колесо — (скорость, ток, duty, поправка, у потолка, на ходу).
struct Cycle {
  double speed;
  double current;
  double duty;
  double correction;
  bool saturated;
  bool moving;
};

std::optional<std::string> run(WheelTelemetry& telemetry, double seconds, const std::vector<Cycle>& wheels,
                               double volts = 41.0) {
  std::optional<std::string> last;
  const int cycles = static_cast<int>(std::lround(seconds / kDt));
  for (int c = 0; c < cycles; ++c) {
    for (std::size_t i = 0; i < wheels.size(); ++i) {
      const auto& w = wheels[i];
      telemetry.add(i, kDt, w.speed, w.current, w.duty, w.correction, w.saturated, w.moving);
    }
    telemetry.addBattery(volts);
    if (auto line = telemetry.tick(kDt)) last = line;
  }
  return last;
}

TEST(WheelTelemetry, StandingRobotWritesNothing) {
  WheelTelemetry telemetry({"left_front", "right_front"}, 15.0);
  const Cycle still{0.0, 0.0, 0.0, kNan, false, false};
  EXPECT_FALSE(run(telemetry, 60.0, {still, still}).has_value());
}

TEST(WheelTelemetry, OneLinePerWindowOfMotionWithMeans) {
  WheelTelemetry telemetry({"left_front", "right_rear"}, 15.0);
  const Cycle forward{1.75, 0.13, 0.093, 0.0002, false, true};
  const Cycle tight{1.75, 0.82, 0.101, 0.0081, false, true};
  int lines = 0;
  std::optional<std::string> line;
  for (int window = 0; window < 3; ++window) {
    line = run(telemetry, 15.0, {forward, tight}, 40.9);
    lines += line.has_value();
  }
  EXPECT_EQ(lines, 3);
  const auto f = fields(*line);
  EXPECT_EQ(f.at("_name"), "wheel_telemetry");
  EXPECT_NEAR(std::stod(f.at("window_s")), 15.0, 0.05);
  EXPECT_NEAR(std::stod(f.at("moving_s")), 15.0, 0.05);
  EXPECT_EQ(f.at("vbat"), "40.9");
  EXPECT_EQ(f.at("left_front_w"), "1.750");
  EXPECT_EQ(f.at("left_front_i"), "0.13");
  EXPECT_EQ(f.at("right_rear_i"), "0.82");
  EXPECT_EQ(f.at("right_rear_duty"), "0.101");
  EXPECT_EQ(f.at("right_rear_corr"), "+0.0081");
  EXPECT_EQ(f.at("left_front_sat"), "0.00");
}

// Знак тока ставит сам VESC (FW 6.05, mcpwm_foc_get_tot_current_filtered): тянет — плюс, тормозит — минус, в обе
// стороны. До 2.5.1 он ещё раз умножался на направление вращения, и тяга при езде назад выходила с минусом.
TEST(WheelTelemetry, CurrentSignTellsPullingFromBrakingInBothDirections) {
  for (const double direction : {1.0, -1.0}) {
    SCOPED_TRACE(direction > 0.0 ? "вперёд" : "назад");
    WheelTelemetry telemetry({"w"}, 2.0);
    auto line = run(telemetry, 2.0, {{direction, 0.5, direction * 0.05, kNan, false, true}});
    ASSERT_TRUE(line.has_value());
    auto f = fields(*line);
    EXPECT_EQ(f.at("w_i"), "0.50") << "колесо тянет";
    EXPECT_EQ(f.at("w_ipk"), "0.50");
    EXPECT_EQ(f.at("w_w"), "1.000");
    EXPECT_EQ(f.count("w_corr"), 0u) << "без регулятора полей поправки нет";

    line = run(telemetry, 2.0, {{direction, -0.3, direction * 0.05, kNan, false, true}});
    ASSERT_TRUE(line.has_value());
    f = fields(*line);
    EXPECT_EQ(f.at("w_i"), "-0.30") << "колесо тормозит";
    EXPECT_EQ(f.at("w_ipk"), "0.30");
  }
}

TEST(WheelTelemetry, ReversingWithinTheWindowDoesNotCancelTheCurrent) {
  WheelTelemetry telemetry({"w"}, 2.0);
  run(telemetry, 1.0, {{1.0, 0.5, 0.05, kNan, false, true}});
  const auto line = run(telemetry, 1.0, {{-1.0, 0.5, -0.05, kNan, false, true}});
  ASSERT_TRUE(line.has_value());
  EXPECT_EQ(fields(*line).at("w_i"), "0.50");
}

TEST(WheelTelemetry, BriefMotionBelowTheMinimumWritesNothing) {
  WheelTelemetry telemetry({"w"}, 15.0, 1.0);
  const Cycle still{0.0, 0.0, 0.0, kNan, false, false};
  const Cycle moving{1.0, 0.2, 0.05, kNan, false, true};
  run(telemetry, 0.5, {moving});
  EXPECT_FALSE(run(telemetry, 14.5, {still}).has_value());
  // Следующее окно: две секунды хода — строка есть, moving_s = 2.
  run(telemetry, 2.0, {moving});
  const auto line = run(telemetry, 13.0, {still});
  ASSERT_TRUE(line.has_value());
  EXPECT_NEAR(std::stod(fields(*line).at("moving_s")), 2.0, 0.05);
}

TEST(WheelTelemetry, MeansAreOverMovingCyclesOnly) {
  WheelTelemetry telemetry({"w"}, 10.0);
  run(telemetry, 5.0, {{2.0, 0.4, 0.1, 0.004, true, true}});
  const auto line = run(telemetry, 5.0, {{0.0, 0.0, 0.0, 0.0, false, false}});
  ASSERT_TRUE(line.has_value());
  const auto f = fields(*line);
  EXPECT_EQ(f.at("w_w"), "2.000");
  EXPECT_EQ(f.at("w_corr"), "+0.0040");
  EXPECT_EQ(f.at("w_sat"), "1.00");
}

TEST(WheelTelemetry, ZeroPeriodIsOff) {
  WheelTelemetry telemetry({"w"}, 0.0);
  EXPECT_FALSE(telemetry.enabled());
  EXPECT_FALSE(run(telemetry, 60.0, {{1.0, 0.2, 0.05, kNan, false, true}}).has_value());
}

TEST(WheelTelemetry, LongStallOfTheLoopDoesNotCountAsMotion) {
  WheelTelemetry telemetry({"w"}, 15.0);
  telemetry.add(0, 30.0, 1.0, 0.2, 0.05, kNan, false, true);  // цикл встал на 30 с
  EXPECT_FALSE(telemetry.tick(30.0).has_value()) << "шаг ограничен 0,1 с: ни окна, ни хода";
}

TEST(WheelTelemetry, BadNumbersAreSkipped) {
  WheelTelemetry telemetry({"w"}, 2.0);
  run(telemetry, 1.0, {{kNan, 0.2, 0.05, kNan, false, true}}, kNan);
  const auto line = run(telemetry, 1.0, {{1.0, 0.2, 0.05, kNan, false, true}}, kNan);
  ASSERT_TRUE(line.has_value());
  const auto f = fields(*line);
  EXPECT_EQ(f.at("w_w"), "1.000");
  EXPECT_EQ(f.count("vbat"), 0u);
}

TEST(WheelTelemetry, FalseDipsAreSummedOverTheWindow) {
  WheelTelemetry telemetry({"left_front", "right_rear"}, 2.0);
  const Cycle forward{0.44, 0.13, 0.024, 0.0002, false, true};
  run(telemetry, 1.0, {forward, forward});
  telemetry.addDips(0, 0);
  telemetry.addDips(1, 2);
  telemetry.addDips(1, 3);
  telemetry.addDips(7, 1);  // такого колеса нет
  auto line = run(telemetry, 1.0, {forward, forward});
  ASSERT_TRUE(line.has_value());
  EXPECT_EQ(fields(*line).at("left_front_dips"), "0");
  EXPECT_EQ(fields(*line).at("right_rear_dips"), "5");

  // Новое окно — новый счёт; фильтр выключен (addDips не зовут) — поля нет.
  line = run(telemetry, 2.0, {forward, forward});
  ASSERT_TRUE(line.has_value());
  EXPECT_EQ(fields(*line).count("right_rear_dips"), 0u);
}

}  // namespace
