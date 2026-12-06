// Explicit error codes, severity levels and [[nodiscard]] Result<T, E> (rule 10).
#pragma once
#include <cstdint>
namespace uav_odom::types
{
enum class [[nodiscard]] ErrorCode : std::uint16_t
{
  kOk = 0x0000U,
  kNotFinite = 0x0101U,
  kOutOfRange = 0x0102U,
  kNonMonotonicTime = 0x0103U,
  kNoPtpLock = 0x0104U,
  kSingularMatrix = 0x0201U,
  kNotPosDef = 0x0202U,
  kNotConverged = 0x0203U,
  kChi2Rejected = 0x0204U,
  kStalePacket = 0x0205U,
  kQueueFull = 0x0301U,
  kPoolExhausted = 0x0302U,
  kTimeoutAck = 0x0303U,
  kEmpty = 0x0304U,
  kParamMismatch = 0x0401U,
  kSerialMismatch = 0x0402U,
  kDiskQuotaExceeded = 0x0403U,
  kBootHeaderInvalid = 0x0404U,
};
enum class Severity : std::uint8_t
{
  kPreArmBlock = 0U,
  kDiag = 1U,
  kDegraded = 2U,
  kCritical = 3U
};
template <typename T, typename E = ErrorCode>
class [[nodiscard]] Result
{
public:
  static constexpr Result ok(const T & val) noexcept { return {val, E::kOk, true}; }
  static constexpr Result err(E code) noexcept { return {T{}, code, false}; }
  [[nodiscard]] constexpr bool is_ok() const noexcept { return ok_; }
  [[nodiscard]] constexpr bool is_err() const noexcept { return !ok_; }
  [[nodiscard]] constexpr const T & value() const noexcept { return value_; }
  [[nodiscard]] constexpr E error() const noexcept { return error_; }
  [[nodiscard]] constexpr T value_or(const T & fb) const noexcept { return ok_ ? value_ : fb; }

private:
  constexpr Result(const T & val, E err, bool ok) noexcept : value_(val), error_(err), ok_(ok) {}
  T value_{};
  E error_{E::kOk};
  bool ok_{false};
};
}  // namespace uav_odom::types
