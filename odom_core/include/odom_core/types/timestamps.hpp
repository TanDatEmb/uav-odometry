// Strong int64_t nanosecond domains (M13, F3, rule 20); cross-domain subtraction is deleted.
#pragma once
#include <cstdint>
#include <type_traits>
namespace uav_odom::types
{
struct PtpDomainTag;
struct Px4DomainTag;
struct CoreDomainTag;
class [[nodiscard]] DurationNs
{
public:
  explicit constexpr DurationNs(std::int64_t ns = 0) noexcept : ns_(ns) {}
  [[nodiscard]] constexpr std::int64_t ns() const noexcept { return ns_; }
  constexpr DurationNs operator-() const noexcept { return DurationNs{-ns_}; }
  constexpr DurationNs operator+(DurationNs o) const noexcept { return DurationNs{ns_ + o.ns_}; }
  constexpr DurationNs operator-(DurationNs o) const noexcept { return DurationNs{ns_ - o.ns_}; }
  [[nodiscard]] constexpr bool operator==(DurationNs o) const noexcept { return ns_ == o.ns_; }
  [[nodiscard]] constexpr bool operator<(DurationNs o) const noexcept { return ns_ < o.ns_; }

private:
  std::int64_t ns_{0};
};
template <typename DomainTag>
class [[nodiscard]] TimePointNs
{
public:
  explicit constexpr TimePointNs(std::int64_t ns = 0) noexcept : ns_(ns) {}
  [[nodiscard]] constexpr std::int64_t ns() const noexcept { return ns_; }
  [[nodiscard]] constexpr bool is_valid() const noexcept { return ns_ > 0; }
  constexpr DurationNs operator-(TimePointNs o) const noexcept { return DurationNs{ns_ - o.ns_}; }
  constexpr TimePointNs operator+(DurationNs d) const noexcept { return TimePointNs{ns_ + d.ns()}; }
  constexpr TimePointNs operator-(DurationNs d) const noexcept { return TimePointNs{ns_ - d.ns()}; }
  [[nodiscard]] constexpr bool operator==(TimePointNs o) const noexcept { return ns_ == o.ns_; }
  [[nodiscard]] constexpr bool operator!=(TimePointNs o) const noexcept { return ns_ != o.ns_; }
  [[nodiscard]] constexpr bool operator<(TimePointNs o) const noexcept { return ns_ < o.ns_; }
  [[nodiscard]] constexpr bool operator<=(TimePointNs o) const noexcept { return ns_ <= o.ns_; }
  [[nodiscard]] constexpr bool operator>(TimePointNs o) const noexcept { return ns_ > o.ns_; }
  [[nodiscard]] constexpr bool operator>=(TimePointNs o) const noexcept { return ns_ >= o.ns_; }

private:
  std::int64_t ns_{0};
};
template <typename TagA, typename TagB, typename = std::enable_if_t<!std::is_same_v<TagA, TagB>>>
DurationNs operator-(TimePointNs<TagA>, TimePointNs<TagB>) = delete;
using PtpTimeNs = TimePointNs<PtpDomainTag>;
using Px4TimeNs = TimePointNs<Px4DomainTag>;
using CoreTimeNs = TimePointNs<CoreDomainTag>;
}  // namespace uav_odom::types
