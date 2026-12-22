// Ложные провалы скорости: eRPM в STATUS рухнул, а вал крутится (krikz/rob_box_project#6750).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace vesc_nexus {

/// Настройки фильтра. Числа по умолчанию — с Rob Box: журналы CAN и проба на весу 22.12.2026, где настоящую скорость
/// давал тахометр из STATUS_5.
struct SpeedDipFilterConfig {
  /// Сколько держать прежнюю скорость, с; провал длиннее — колесо и правда замедлилось, дальше верим замеру.
  /// 0 — фильтр выключен.
  double hold_time{0.25};
  /// На какой скорости бывают провалы, |eRPM|: ниже колесо почти стоит, выше мотор проскакивает опоздавший датчик.
  double min_erpm{60.0};
  double max_erpm{400.0};
  /// Провал начинается замером ниже этой доли средней скорости последних замеров…
  double drop{0.7};
  /// …и кончается замером не ниже этой.
  double recovery{0.85};
  /// Команда упала ниже этой доли прежней — колесо тормозят, это не провал.
  double duty_share{0.8};
  /// Пауза между замерами длиннее этой — прежняя скорость больше не свидетель, с.
  double max_gap{0.1};
};

/// Один фильтр на VESC. Чистая арифметика без ROS и часов: время приходит аргументом, тесты гоняют его на записях.
///
/// Мотор с датчиками Холла на медленном ходу: фронт одного датчика приходит позже, чем ждёт прошивка (FW 6.05), угол
/// встаёт на краю сектора, и защита ФАПЧ обрезает её скорость — а это и есть eRPM в STATUS. Обратно оценка возвращается
/// за 100–180 мс. Вал всё это время крутится ровно, тахометр шагов не теряет. Регулятор скорости провалу верил и
/// добавлял ход: на Rob Box два колеса из четырёх ехали на 6–19 % быстрее команды 0,03–0,05 м/с и дёргались.
///
/// От настоящего торможения провал отличает команда: скорость упала, а duty прежний. Пока это так, но не дольше
/// hold_time, фильтр отдаёт среднюю скорость до провала. Колесо, которое и правда остановили, видно через hold_time.
class SpeedDipFilter {
public:
  SpeedDipFilter() = default;
  explicit SpeedDipFilter(const SpeedDipFilterConfig& config) : config_(config) {}

  /// Очередной замер из STATUS.
  /// @param time_s          когда пришёл, с; любые монотонные часы
  /// @param erpm            eRPM из STATUS
  /// @param commanded_duty  duty последней команды; 0 — мотор тормозит, отпущен или управляется не через duty
  /// @return eRPM, которому можно верить: сам замер, в провале — средняя скорость до него
  double update(double time_s, double erpm, double commanded_duty);

  /// Последний замер — провал, update() вернул прежнюю скорость.
  bool holding() const { return holding_; }
  /// Сколько провалов было с создания фильтра.
  std::uint64_t dips() const { return dips_; }
  /// Забыть прежние замеры и выйти из провала; счётчик провалов остаётся.
  void reset();
  const SpeedDipFilterConfig& config() const { return config_; }

private:
  struct Sample {
    double erpm{0.0};
    double duty{0.0};
  };
  static constexpr std::size_t kHistory = 5;     // замеров в средней скорости (~0,1 с при STATUS 50 Гц)
  static constexpr std::size_t kMinHistory = 2;  // по одному замеру судить рано

  void remember(double erpm, double duty);
  Sample average() const;
  /// Команда того же знака, что reference, и не слабее её доли duty_share.
  bool sameCommand(double duty, double reference) const;

  SpeedDipFilterConfig config_;
  std::array<Sample, kHistory> history_{};
  std::size_t count_{0};
  std::size_t next_{0};
  bool has_time_{false};
  double last_time_s_{0.0};
  bool holding_{false};
  double held_since_s_{0.0};
  Sample held_;  // скорость до провала и duty, при котором она была
  std::uint64_t dips_{0};
};

}  // namespace vesc_nexus
