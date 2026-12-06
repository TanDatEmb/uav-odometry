// Lock-free static SPSC ring buffer with cache-line separation (F8, F10, rule 10).
#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

#include "odom_core/types/result.hpp"
namespace uav_odom::types
{
inline constexpr std::size_t kCacheLineBytes = 64U;
template <typename T, std::size_t Capacity>
class SpscQueue
{
  static_assert(Capacity >= 2U && ((Capacity & (Capacity - 1U)) == 0U), "power of two >= 2");
  static_assert(std::is_trivially_copyable_v<T>, "trivially copyable T required");

public:
  // RT_HOT_BEGIN
  ErrorCode try_push(const T & item) noexcept
  {
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    if ((tail - head_.load(std::memory_order_acquire)) >= Capacity) {
      return ErrorCode::kQueueFull;
    }
    ring_[tail & kMask] = item;
    tail_.store(tail + 1U, std::memory_order_release);
    return ErrorCode::kOk;
  }
  ErrorCode try_pop(T & out) noexcept
  {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    if (head == tail_.load(std::memory_order_acquire)) {
      return ErrorCode::kEmpty;
    }
    out = ring_[head & kMask];
    head_.store(head + 1U, std::memory_order_release);
    return ErrorCode::kOk;
  }
  [[nodiscard]] std::size_t size_approx() const noexcept
  {
    return tail_.load(std::memory_order_acquire) - head_.load(std::memory_order_acquire);
  }
  [[nodiscard]] bool empty() const noexcept { return size_approx() == 0U; }
  [[nodiscard]] static constexpr std::size_t capacity() noexcept { return Capacity; }
  // RT_HOT_END
private:
  static constexpr std::size_t kMask = Capacity - 1U;
  alignas(kCacheLineBytes) std::atomic<std::size_t> head_{0U};
  alignas(kCacheLineBytes) std::atomic<std::size_t> tail_{0U};
  alignas(kCacheLineBytes) std::array<T, Capacity> ring_{};
};
}  // namespace uav_odom::types
