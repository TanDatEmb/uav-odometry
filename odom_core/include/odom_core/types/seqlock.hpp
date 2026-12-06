// Lock-free 1-writer / N-reader SeqLock with atomic words (TSan & ARM64 safe, F8, rule 10).
#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

#include "odom_core/types/spsc_queue.hpp"
namespace uav_odom::types
{
template <typename T>
class SeqLock
{
  static_assert(std::is_trivially_copyable_v<T>, "SeqLock requires trivially copyable T");

public:
  // RT_HOT_BEGIN
  void write(const T & value) noexcept
  {
    std::array<std::uint64_t, kWordCount> buf{};
    std::memcpy(buf.data(), static_cast<const void *>(&value), sizeof(T));
    const std::uint64_t seq = seq_.fetch_add(1U, std::memory_order_acq_rel);
    for (std::size_t idx = 0U; idx < kWordCount; ++idx) {
      words_[idx].store(buf[idx], std::memory_order_release);
    }
    seq_.store(seq + 2U, std::memory_order_release);
  }
  [[nodiscard]] bool try_read(T & out) const noexcept
  {
    const std::uint64_t s1 = seq_.load(std::memory_order_acquire);
    if (s1 == 0U || (s1 & 1U) != 0U) {
      return false;
    }
    std::array<std::uint64_t, kWordCount> buf{};
    for (std::size_t idx = 0U; idx < kWordCount; ++idx) {
      buf[idx] = words_[idx].load(std::memory_order_acquire);
    }
    if (seq_.load(std::memory_order_acquire) != s1) {
      return false;
    }
    std::memcpy(static_cast<void *>(&out), buf.data(), sizeof(T));
    return true;
  }
  [[nodiscard]] std::uint64_t seq() const noexcept { return seq_.load(std::memory_order_acquire); }
  // RT_HOT_END
private:
  static constexpr std::size_t kWordCount =
    (sizeof(T) + sizeof(std::uint64_t) - 1U) / sizeof(std::uint64_t);
  alignas(kCacheLineBytes) std::atomic<std::uint64_t> seq_{0U};
  alignas(kCacheLineBytes) std::array<std::atomic<std::uint64_t>, kWordCount> words_{};
};
}  // namespace uav_odom::types
