// Mid-360S UDP decoder (spherical, Cartesian high/low, IMU, PTP-only, SI units; L0, F2).
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "livox_driver/params_generated.hpp"
namespace livox_driver
{
using Vec3d = std::array<double, 3>;
inline constexpr std::uint8_t kFlagNoReturn = 0x01U, kFlagUdpGap = 0x02U, kFlagInvalidAngle = 0x04U;
inline constexpr double kStdGravityMps2 = 9.80665;
inline constexpr double kDefaultAccelBandMps2 = params::kAccelUnitBand.value;
inline constexpr std::size_t kDefaultScanMaxPoints =
  static_cast<std::size_t>(params::kLivoxScanMaxPoints.value);
inline constexpr std::uint64_t kDefaultStaleNs =
  static_cast<std::uint64_t>(params::kLivoxStaleTimeout.value * 1e9);
inline constexpr std::uint64_t kMaxScanOffsetNs = 0xFFFFFFFFULL;  // UINT32 t_ns max (ADR-0003)
enum class DecodeStatus : std::uint8_t
{
  kOk = 0U,
  kTooShort,
  kUnsupportedType,
  kLengthMismatch,
  kNoPoints
};
struct DecodedPoint
{
  float x_m{0.0F}, y_m{0.0F}, z_m{0.0F}, range_m{0.0F}, azimuth_rad{0.0F}, elevation_rad{0.0F};
  std::uint64_t timestamp_ns{0U};
  std::uint8_t reflectivity{0U}, tag{0U}, flags{0U};
};
struct DecodedPointPacket
{
  DecodeStatus status{DecodeStatus::kTooShort};
  std::uint16_t udp_cnt{0U};
  std::uint8_t data_type{0U}, time_type{0U};
  bool ptp_valid{false};
  std::vector<DecodedPoint> points;
};
struct DecodedImuPacket
{
  bool layout_ok{false}, ptp_valid{false}, values_finite{false};
  std::uint8_t time_type{0U};
  std::uint64_t timestamp_ns{0U};
  Vec3d gyro_flu_radps{0.0, 0.0, 0.0}, accel_flu_g{0.0, 0.0, 0.0};
};
[[nodiscard]] DecodedPointPacket decode_point_packet(const std::uint8_t * data, std::size_t size);
[[nodiscard]] DecodedImuPacket decode_imu_packet(const std::uint8_t * data, std::size_t size);
// Sensor state read by the control query (vendor protocol Mid-360 series: 0x8006, 0x8007, 0x8011).
inline constexpr std::int32_t kTempUnknown = INT32_MIN;
struct SensorStatus
{
  bool seen{false};
  std::uint8_t work_state{0U};  // 0x01 sampling, 0x02 idle, 0x04 error, 0x05 self-check, ...
  std::int32_t core_temp_centi{kTempUnknown};  // 0.01 degC
  std::array<std::uint32_t, 8U> hms{};         // id in bits 31..16, level in bits 7..0
};
// `data` is LivoxLidarDiagInternalInfoResponse::data: param_num of {key u16, length u16, value}.
// Reads at most `max_bytes`; a malformed list returns false and leaves `out` unchanged.
[[nodiscard]] bool parse_sensor_status(
  const std::uint8_t * data, std::size_t max_bytes, std::uint16_t param_num, SensorStatus & out);
// The SDK asks for a fixed key list; the Mid-360S answers every key it supports and sets return
// code 0x20 ("parameter not supported") for the rest. Measured on a real sensor: ret 0x20 with 31
// valid values. Any other non-zero code is a failure.
[[nodiscard]] constexpr bool query_answer_usable(std::uint8_t ret_code) noexcept
{
  return ret_code == 0U || ret_code == 0x20U;
}
// Vendor work state asked for at start: 0x01 sampling, 0x02 idle (bench runs only).
[[nodiscard]] constexpr std::uint8_t target_work_state(bool hold_idle) noexcept
{
  return hold_idle ? 0x02U : 0x01U;
}
// Highest HMS level in the list: 1 info, 2 warning, 3 error, 4 fatal (vendor HMS table), 0 none.
[[nodiscard]] std::uint8_t worst_hms_level(const SensorStatus & s) noexcept;
[[nodiscard]] inline Vec3d convert_imu_accel_mps2(const Vec3d & g) noexcept
{
  return {g[0] * kStdGravityMps2, g[1] * kStdGravityMps2, g[2] * kStdGravityMps2};
}
[[nodiscard]] bool check_stationary_accel_norm(const Vec3d & a, double gamma, double band) noexcept;
struct UdpContinuityTracker
{
  bool has_prev{false};
  std::uint16_t prev{0U};
  [[nodiscard]] bool update(std::uint16_t cnt) noexcept
  {
    const bool brk =
      std::exchange(has_prev, true) && (cnt != static_cast<std::uint16_t>(prev + 1U));
    prev = cnt;
    return brk;
  }
};
// Selects one lidar for the odometry stream; any ambiguity fails closed (no stream accepted).
struct DeviceRegistry
{
  std::string primary_serial;
  std::map<std::uint32_t, std::string> seen;
  std::uint32_t primary{0U};
  bool has_primary{false}, multi_fault{false};
  bool observe(std::uint32_t h, const std::string & sn)
  {
    const auto it = seen.find(h);
    const bool changed = it != seen.end() && it->second != sn;
    if (changed && has_primary && primary == h) {
      has_primary = false;
    }
    seen[h] = sn;
    if (!primary_serial.empty()) {
      if (sn == primary_serial) {
        primary = h;
        has_primary = true;
      }
    }
    else if (changed || (has_primary && primary != h)) {
      multi_fault = true;
      has_primary = false;
    }
    else if (!multi_fault) {
      primary = h;
      has_primary = true;
    }
    return accepts(h);
  }
  [[nodiscard]] bool accepts(std::uint32_t h) const noexcept
  {
    return !multi_fault && has_primary && primary == h;
  }
};
// Bitmask of SDK2 commands (0=spherical, 1=normal, 2=IMU, optional 3=scan_pattern, 4=dual_emit).
struct ConfigHandshake
{
  enum class Ack : std::uint8_t
  {
    kIgnored,
    kDone,
    kRetry,
    kFailed
  };
  static constexpr std::uint8_t kCoreMask = 0x07U, kMaxTries = 3U;
  static constexpr std::size_t kMaxCmds = 5U;
  std::uint8_t pending{0U};
  std::array<std::uint8_t, kMaxCmds> tries{};
  bool failed{false};
  void reset(std::uint8_t mask = kCoreMask)
  {
    pending = mask;
    tries = {};
    failed = false;
  }
  [[nodiscard]] bool begin(std::size_t i)
  {
    const bool ok = i < kMaxCmds && ((pending >> i) & 1U) != 0U && tries[i] < kMaxTries;
    if (ok) {
      ++tries[i];
    }
    return ok;
  }
  Ack on_ack(std::size_t i, bool ok, bool timeout)
  {
    if (i >= kMaxCmds || ((pending >> i) & 1U) == 0U) {
      return Ack::kIgnored;
    }
    if (ok) {
      pending = static_cast<std::uint8_t>(pending & ~(1U << i));
      return Ack::kDone;
    }
    if (timeout && tries[i] < kMaxTries) {
      return Ack::kRetry;
    }
    pending = 0U;
    failed = true;
    return Ack::kFailed;
  }
  [[nodiscard]] bool ready() const noexcept { return !failed && pending == 0U; }
};
struct ScanBatch
{
  std::uint64_t t_start_ns{0U};
  bool udp_gap{false};
  std::vector<DecodedPoint> points;
};
struct ScanFrameBuilder
{
  std::uint64_t period_ns{100'000'000ULL}, last_ts_ns{0U}, udp_breaks{0U};
  std::size_t max_points{kDefaultScanMaxPoints}, last_push_accepted{0U};
  std::uint64_t scan_overflows{0U}, overflow_drops{0U};
  UdpContinuityTracker tracker{};
  bool pending_break{false}, cur_overflowed{false};
  ScanBatch cur{};
  std::size_t push(const DecodedPointPacket & pkt, std::vector<ScanBatch> & out)
  {
    last_push_accepted = 0U;
    const bool ok = (pkt.status == DecodeStatus::kOk), gap = ok && tracker.update(pkt.udp_cnt);
    udp_breaks += gap ? 1U : 0U;
    pending_break = pending_break || !ok || gap || !pkt.ptp_valid;
    if (!ok || !pkt.ptp_valid) {
      return ok ? pkt.points.size() : 0U;
    }
    const auto lim = (period_ns && period_ns <= kMaxScanOffsetNs) ? period_ns : kMaxScanOffsetNs;
    const std::size_t cap = max_points > 0U ? max_points : kDefaultScanMaxPoints;
    for (DecodedPoint pt : pkt.points) {
      if (last_ts_ns != 0U && pt.timestamp_ns < last_ts_ns) {
        if (!cur.points.empty()) {
          cur.udp_gap = true;
          cur.points.back().flags |= kFlagUdpGap;
        }
        pending_break = true;
        ++udp_breaks;
        continue;
      }
      if (!cur.points.empty() && (pt.timestamp_ns - cur.t_start_ns >= lim)) {
        cur.udp_gap = cur.udp_gap || pending_break;
        cur.points.back().flags |= static_cast<std::uint8_t>(pending_break ? kFlagUdpGap : 0U);
        out.push_back(std::move(cur));
        cur = {};
        cur_overflowed = false;
      }
      if (cur.points.size() >= cap) {
        if (!cur_overflowed) {
          cur_overflowed = true;
          ++scan_overflows;
          ++udp_breaks;
          cur.udp_gap = true;
          cur.points.back().flags |= kFlagUdpGap;
        }
        pending_break = true;
        ++overflow_drops;
        continue;
      }
      cur.t_start_ns = cur.points.empty() ? pt.timestamp_ns : cur.t_start_ns;
      pt.flags = static_cast<std::uint8_t>(pt.flags | (pending_break ? kFlagUdpGap : 0U));
      cur.udp_gap = cur.udp_gap || pending_break;
      pending_break = false;
      last_ts_ns = pt.timestamp_ns;
      cur.points.push_back(pt);
      ++last_push_accepted;
    }
    return 0U;
  }
};
}  // namespace livox_driver
