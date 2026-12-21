// Регулятор скорости колеса поверх duty: прямая связь по калибровке и ПИ по ошибке скорости (krikz/rob_box_project#6733).
#pragma once

namespace vesc_nexus {

/// Настройки регулятора. Все поправки — в долях duty, поэтому не зависят от радиуса колеса и редуктора.
struct WheelSpeedRegulatorConfig {
  /// Пропорциональная часть: доля duty на единицу ошибки, приведённой к duty (ошибка скорости / скорость при duty 1).
  double kp{0.1};
  /// Интегральная часть, 1/с: за секунду интеграл набирает ki × ошибку (в долях duty).
  double ki{3.0};
  /// Потолок интеграла, доля duty: больше этого регулятор к прямой связи не добавит и не убавит (застрявшее колесо
  /// не получает растущее напряжение).
  double integral_limit{0.05};
  /// Постоянная времени ожидаемого отклика колеса на команду, с. Ошибка считается от ожидаемой скорости, а не от
  /// самой команды: пока колесо разгоняется как положено, интеграл не копится и перерегулирования на старте нет.
  double response_time{0.08};
  /// Потолок |duty| на выходе.
  double max_duty{1.0};
};

/// Один регулятор на колесо. Чистая арифметика без ROS и часов: время приходит аргументом, тесты гоняют его на модели.
///
/// duty = цель / скорость_при_duty_1 + kp·e + ∫ki·e dt, где e = (ожидаемая скорость − измеренная) / скорость_при_duty_1.
/// Ожидаемая скорость — команда, пропущенная через первый порядок с постоянной response_time.
/// Знак duty всегда совпадает со знаком команды: тормозит противо-ЭДС, обратного напряжения регулятор не даёт.
/// Нулевая команда — duty 0 и сброс: на стоящем роботе интеграл не копится.
class WheelSpeedRegulator {
public:
  WheelSpeedRegulator() = default;
  explicit WheelSpeedRegulator(const WheelSpeedRegulatorConfig& config) : config_(config) {}

  /// Забыть интеграл и ожидаемую скорость (стоп, сторож статусов, активация).
  void reset();

  /// Шаг регулятора.
  /// @param target             команда, рад/с колеса; ноль (или не число) — сброс и duty 0
  /// @param measured           скорость колеса по eRPM, рад/с; не число — считается равной ожидаемой (ошибки нет)
  /// @param speed_at_full_duty скорость колеса при duty 1 на нынешнем напряжении, рад/с, > 0 (иначе duty 0)
  /// @param dt                 время с прошлого шага, с; не число и отрицательное — 0, больше 0,1 с — 0,1 с
  /// @return duty в [-max_duty, max_duty], знак — как у target
  double update(double target, double measured, double speed_at_full_duty, double dt);

  /// Накопленная поправка, доля duty.
  double integral() const { return integral_; }
  /// Скорость, которую регулятор ждёт от колеса к следующему шагу, рад/с.
  double expected() const { return expected_; }
  /// Интеграл упёрся в потолок: колесо не выходит на команду (заклинило, перегружено, неверная калибровка).
  bool saturated() const { return saturated_; }
  const WheelSpeedRegulatorConfig& config() const { return config_; }

private:
  WheelSpeedRegulatorConfig config_;
  double integral_{0.0};
  double expected_{0.0};
  int direction_{0};  // знак прошлой команды: -1, 0 (стояли), +1
  bool saturated_{false};
};

}  // namespace vesc_nexus
