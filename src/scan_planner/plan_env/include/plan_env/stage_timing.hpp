#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <rclcpp/rclcpp.hpp>

// One bounded sample window per instrumented callback site.
class StageTiming {
 public:
  using Clock = std::chrono::steady_clock;
  void record(rclcpp::Logger logger, const char* stage, double ms) {
    if (!std::isfinite(ms) || ms < 0.) return;
    samples_[cursor_] = ms;
    cursor_ = (cursor_ + 1) % samples_.size();
    count_ = std::min(count_ + 1, samples_.size());
    const auto now = Clock::now();
    if (count_ > 1 && now - reported_ < std::chrono::seconds(5)) return;
    reported_ = now;
    auto sorted = samples_;
    std::sort(sorted.begin(), sorted.begin() + count_);
    RCLCPP_INFO(logger, "planning_timing stage=%s n=%zu p50_ms=%.3f p95_ms=%.3f max_ms=%.3f",
                stage, count_, sorted[(count_-1)/2], sorted[(95*count_+99)/100-1], sorted[count_-1]);
  }
  static double elapsed(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  }
 private:
  std::array<double, 128> samples_{};
  size_t count_ = 0, cursor_ = 0;
  Clock::time_point reported_{};
};
