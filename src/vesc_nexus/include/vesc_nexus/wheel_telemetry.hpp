// Сводка колёс в журнал: раз в окно, только если колёса крутились (krikz/rob_box_project#4283).
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace vesc_nexus {

/// Счётчик сводки колёс за окно. Чистая арифметика без ROS и часов: время приходит шагами dt.
///
/// Строка — logfmt, её разбирает LogQL (`| logfmt`) в Loki/Grafana:
///   wheel_telemetry window_s=15.0 moving_s=12.3 vbat=40.9 left_front_w=1.750 left_front_wmax=1.802
///   left_front_i=0.13 left_front_ipk=0.40 left_front_duty=0.093 left_front_corr=+0.0002 left_front_sat=0.00
///   left_front_dips=0 …
/// Всё — по циклам, когда колесо на ходу: w — средняя |скорость| колеса, рад/с; wmax — наибольшая; i — средний ток
/// мотора, А, как его шлёт VESC в STATUS: тянет — плюс, тормозит — минус, и вперёд, и назад; ipk — наибольший |ток|;
/// duty — средний |duty| из STATUS; corr — средняя поправка регулятора режима speed по направлению, доля duty (нет
/// регулятора — полей corr/sat нет); sat — доля циклов, когда поправка у потолка; dips — сколько за окно было ложных
/// провалов eRPM (SpeedDipFilter; фильтр выключен — поля нет): десятки — смотреть датчики Холла и их разъём.
/// vbat — наименьшее напряжение, В.
class WheelTelemetry {
public:
  /// @param labels      имена колёс в ключах строки (без пробелов и «=»)
  /// @param period      длина окна, с; 0 и меньше — сводка выключена
  /// @param min_moving  сколько секунд хода за окно нужно, чтобы строка вышла (стоящий робот журнал не пишет)
  WheelTelemetry(std::vector<std::string> labels, double period, double min_moving = 1.0);

  bool enabled() const { return period_ > 0.0; }

  /// Замер колеса i за цикл длиной dt. moving — колесо на ходу (крутится или ему дан ход); стоящее не считается.
  /// correction — поправка регулятора по направлению; NaN — регулятора нет.
  void add(std::size_t i, double dt, double speed, double current, double duty, double correction, bool saturated,
           bool moving);
  /// Ложные провалы eRPM колеса i с прошлого вызова. Не вызывали за окно — поля dips в строке нет.
  void addDips(std::size_t i, std::uint64_t count);
  /// Напряжение батареи (наименьшее за окно).
  void addBattery(double volts);
  /// Конец цикла длиной dt. Строка — если окно истекло и ход в нём был не меньше min_moving; окно начинается заново.
  std::optional<std::string> tick(double dt);
  /// Начать окно заново (активация компонента).
  void reset();

private:
  struct Wheel {
    double cycles{0.0};
    double speed_sum{0.0};
    double speed_max{0.0};
    double current_sum{0.0};
    double current_peak{0.0};
    double duty_sum{0.0};
    double correction_sum{0.0};
    double correction_cycles{0.0};
    double saturated_cycles{0.0};
    std::optional<std::uint64_t> dips;
  };

  static double step(double dt);

  std::vector<std::string> labels_;
  double period_;
  double min_moving_;
  double window_s_{0.0};
  double moving_s_{0.0};
  double battery_min_{0.0};
  bool moving_this_cycle_{false};
  std::vector<Wheel> wheels_;
};

}  // namespace vesc_nexus
