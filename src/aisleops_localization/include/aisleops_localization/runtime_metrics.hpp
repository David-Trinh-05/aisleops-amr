#ifndef AISLEOPS_LOCALIZATION__RUNTIME_METRICS_HPP_
#define AISLEOPS_LOCALIZATION__RUNTIME_METRICS_HPP_

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <string>
#include <sys/resource.h>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>

namespace aisleops
{
// One instance per single-threaded executor. Never used for control decisions.
class RuntimeMetrics
{
  using Clock = std::chrono::steady_clock;
  using Report = diagnostic_msgs::msg::DiagnosticArray;

public:
  RuntimeMetrics(rclcpp::Node & node, const char * callback)
  : node_(node), callback_(callback),
    publisher_(node.create_publisher<Report>("localization/runtime", 10)) {}

  template<typename Work>
  void measure(Work && work)
  {
    const auto start = Clock::now();
    work();
    const auto elapsed = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    ++count_;
    total_us_ += elapsed;
    max_us_ = std::max(max_us_, elapsed);
  }

  void publish(const std::string & state, Clock::time_point last_input, bool healthy)
  {
    const auto now = Clock::now();
    const auto cpu = std::clock();
    const double seconds = std::chrono::duration<double>(now - last_wall_).count();
    Report report;
    report.header.stamp = node_.now();
    auto & status = report.status.emplace_back();
    status.name = node_.get_fully_qualified_name();
    status.message = state;
    status.level = healthy ? status.OK : status.WARN;
    status.hardware_id = "warehouse_sim";
    const auto add = [&status](const char * key, const std::string & value) {
        auto & field = status.values.emplace_back();
        field.key = key;
        field.value = value;
      };
    add("callback", callback_);
    add("window_s", std::to_string(seconds));
    add("calls", std::to_string(count_));
    add("total_us", std::to_string(total_us_));
    add("max_us", std::to_string(max_us_));
    if (last_input != Clock::time_point{}) {
      const auto age = std::chrono::duration<double, std::milli>(now - last_input).count();
      add("input_age_ms", std::to_string(age));
    }
    if (cpu >= last_cpu_ && last_cpu_ >= 0 && seconds > 0.0) {
      add("cpu_pct", std::to_string(100.0 * (cpu - last_cpu_) / CLOCKS_PER_SEC / seconds));
    }
    struct rusage usage {};
    if (getrusage(RUSAGE_SELF, &usage) == 0) {
      add("peak_rss_kib", std::to_string(usage.ru_maxrss));
    }
    last_wall_ = now;
    last_cpu_ = cpu;
    count_ = 0;
    total_us_ = max_us_ = 0.0;
    publisher_->publish(report);
  }

private:
  rclcpp::Node & node_;
  const std::string callback_;
  rclcpp::Publisher<Report>::SharedPtr publisher_;
  Clock::time_point last_wall_{Clock::now()};
  std::clock_t last_cpu_{std::clock()};
  std::uint64_t count_{0};
  double total_us_{0.0};
  double max_us_{0.0};
};
}  // namespace aisleops

#endif  // AISLEOPS_LOCALIZATION__RUNTIME_METRICS_HPP_
