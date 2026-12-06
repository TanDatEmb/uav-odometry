// Zero-allocation timing and overrun counter modeled on PX4 lib/perf (P3, rule 10).
#pragma once
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

#include "odom_core/types/timestamps.hpp"
namespace uav_odom::health
{
class PerfCounter
{
public:
  struct [[nodiscard]] Snapshot
  {
    std::uint64_t count{0U}, overruns{0U};
    std::int64_t min_ns{0}, max_ns{0}, p99_ns{0};
    double mean_ns{0.0};
  };
  explicit constexpr PerfCounter(types::DurationNs budget_ns) noexcept : budget_ns_(budget_ns) {}
  // RT_HOT_BEGIN
  void record(types::DurationNs elapsed_ns) noexcept
  {
    const std::int64_t val = (elapsed_ns.ns() > 0) ? elapsed_ns.ns() : 0;
    min_ns_ = (count_ == 0U || val < min_ns_) ? val : min_ns_;
    max_ns_ = (count_ == 0U || val > max_ns_) ? val : max_ns_;
    overruns_ += (budget_ns_.ns() > 0 && val > budget_ns_.ns()) ? 1U : 0U;
    ++count_;
    sum_ns_ += static_cast<double>(val);
    samples_[head_] = val;
    head_ = (head_ + 1U) & kWindowMask;
    filled_ += (filled_ < kWindowSize) ? 1U : 0U;
  }
  // RT_HOT_END
  Snapshot snapshot() const noexcept
  {
    if (count_ == 0U) {
      return Snapshot{};
    }
    auto copy = samples_;
    const std::size_t idx = ((filled_ - 1U) * kP99Num) / kP99Den;
    std::nth_element(
      copy.begin(), copy.begin() + static_cast<std::ptrdiff_t>(idx),
      copy.begin() + static_cast<std::ptrdiff_t>(filled_));
    return Snapshot{count_,  overruns_, min_ns_,
                    max_ns_, copy[idx], sum_ns_ / static_cast<double>(count_)};
  }
  void reset() noexcept { *this = PerfCounter{budget_ns_}; }

private:
  static constexpr std::size_t kWindowSize = 256U, kWindowMask = kWindowSize - 1U;
  static constexpr std::size_t kP99Num = 99U, kP99Den = 100U;
  types::DurationNs budget_ns_{};
  std::uint64_t count_{0U}, overruns_{0U};
  std::int64_t min_ns_{0}, max_ns_{0};
  double sum_ns_{0.0};
  std::array<std::int64_t, kWindowSize> samples_{};
  std::size_t head_{0U}, filled_{0U};
};
}  // namespace uav_odom::health
