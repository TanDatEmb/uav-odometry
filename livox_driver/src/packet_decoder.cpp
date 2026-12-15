#include "livox_driver/packet_decoder.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
namespace livox_driver
{
namespace
{
constexpr std::size_t kHdr = 36U, kImuBytes = 24U;
constexpr std::array<std::size_t, 4> kPtBytes{0U, 14U, 8U, 10U};  // CartHi, CartLo, Sph
constexpr std::uint8_t kTypeImu = 0U, kTypeCartHi = 1U, kTypeSph = 3U, kPtp = 1U;
constexpr double kPi = 3.14159265358979323846, kRadPerCdeg = kPi / 18000.0;
template <typename T>
T rd(const std::uint8_t * p) noexcept
{
  T v{};
  std::memcpy(&v, p, sizeof(T));
  return v;
}
double norm3(const Vec3d & v) noexcept
{
  const bool ok = std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
  return ok ? std::hypot(std::hypot(v[0], v[1]), v[2]) : -1.0;
}
DecodedPoint decode_pt(const std::uint8_t * p, std::uint8_t type, std::uint64_t ts) noexcept
{
  auto f = [](double v) { return static_cast<float>(v); };
  if (type == kTypeSph) {
    const auto d = rd<std::uint32_t>(p);
    const auto th = rd<std::uint16_t>(p + 4U), ph = rd<std::uint16_t>(p + 6U);
    if (th > 18000U || ph > 36000U) {
      return {0, 0, 0, 0, 0, 0, ts, p[8U], p[9U], kFlagInvalidAngle};
    }
    const double az = ph * kRadPerCdeg, el = (kPi * 0.5) - (th * kRadPerCdeg);
    if (d == 0U) {
      return {0, 0, 0, 0, f(az), f(el), ts, p[8U], p[9U], kFlagNoReturn};
    }
    const double r = d * 1e-3, rc = r * std::cos(el);
    const float x = f(rc * std::cos(az)), y = f(rc * std::sin(az)), z = f(r * std::sin(el));
    return {x, y, z, f(r), f(az), f(el), ts, p[8U], p[9U], 0U};
  }
  const bool hi = (type == kTypeCartHi);
  const double x = hi ? rd<std::int32_t>(p) * 1e-3 : rd<std::int16_t>(p) * 1e-2;
  const double y = hi ? rd<std::int32_t>(p + 4U) * 1e-3 : rd<std::int16_t>(p + 2U) * 1e-2;
  const double z = hi ? rd<std::int32_t>(p + 8U) * 1e-3 : rd<std::int16_t>(p + 4U) * 1e-2;
  const std::uint8_t rf = p[hi ? 12U : 6U], tg = p[hi ? 13U : 7U];
  const double h = std::hypot(x, y), r = std::hypot(h, z);
  if (!(r > 0.0) || !std::isfinite(r)) {
    return {0, 0, 0, 0, 0, 0, ts, rf, tg, kFlagInvalidAngle};
  }
  return {f(x), f(y), f(z), f(r), f(std::atan2(y, x)), f(std::atan2(z, h)), ts, rf, tg, 0U};
}
}  // namespace
DecodedPointPacket decode_point_packet(const std::uint8_t * data, std::size_t size)
{
  DecodedPointPacket out{};
  if (data == nullptr || size < kHdr) {
    return out;
  }
  const auto iv = rd<std::uint16_t>(data + 3U), n = rd<std::uint16_t>(data + 5U);
  out.udp_cnt = rd<std::uint16_t>(data + 7U);
  out.data_type = data[10U];
  out.time_type = data[11U];
  const bool ok = (out.data_type >= 1U) && (out.data_type <= kTypeSph);
  const std::size_t st = ok ? kPtBytes[out.data_type] : 0U;
  if (!ok || size != kHdr + (static_cast<std::size_t>(n) * st) || n == 0U) {
    out.status = !ok ? DecodeStatus::kUnsupportedType
                     : (n == 0U ? DecodeStatus::kNoPoints : DecodeStatus::kLengthMismatch);
    return out;
  }
  const auto t0 = rd<std::uint64_t>(data + 28U);
  out.ptp_valid = (out.time_type == kPtp) && (t0 != 0U);
  const std::uint64_t span = static_cast<std::uint64_t>(iv) * 100ULL;
  out.points.reserve(n);
  for (std::size_t i = 0U; i < n; ++i) {
    const std::uint64_t ts = out.ptp_valid ? (t0 + (n > 1U ? (i * span) / (n - 1U) : 0U)) : 0U;
    out.points.push_back(decode_pt(data + kHdr + (i * st), out.data_type, ts));
  }
  out.status = DecodeStatus::kOk;
  return out;
}
DecodedImuPacket decode_imu_packet(const std::uint8_t * data, std::size_t size)
{
  DecodedImuPacket out{};
  if (data == nullptr || size != kHdr + kImuBytes || data[10U] != kTypeImu) {
    return out;
  }
  out.layout_ok = true;
  out.time_type = data[11U];
  const auto ts = rd<std::uint64_t>(data + 28U);
  if (out.ptp_valid = (out.time_type == kPtp) && (ts != 0U); !out.ptp_valid) {
    return out;
  }
  out.timestamp_ns = ts;
  for (std::size_t k = 0U; k < 3U; ++k) {
    out.gyro_flu_radps[k] = rd<float>(data + kHdr + (k * 4U));
    out.accel_flu_g[k] = rd<float>(data + kHdr + ((k + 3U) * 4U));
  }
  out.values_finite = (norm3(out.gyro_flu_radps) >= 0.0) && (norm3(out.accel_flu_g) >= 0.0);
  return out;
}
bool parse_sensor_status(
  const std::uint8_t * data, std::size_t max_bytes, std::uint16_t param_num, SensorStatus & out)
{
  if (data == nullptr || param_num == 0U) {
    return false;
  }
  SensorStatus got = out;
  std::size_t off = 0U;
  for (std::uint16_t i = 0U; i < param_num; ++i) {
    if (max_bytes < off || max_bytes - off < 4U) {
      return false;
    }
    const auto key = rd<std::uint16_t>(data + off);
    const auto len = static_cast<std::size_t>(rd<std::uint16_t>(data + off + 2U));
    if (max_bytes - off - 4U < len) {
      return false;
    }
    const std::uint8_t * v = data + off + 4U;
    // A known key with the wrong length is a malformed answer, not an unknown key.
    if (key == 0x8006U) {
      if (len != 1U) {
        return false;
      }
      got.work_state = v[0];
    }
    else if (key == 0x8007U) {
      if (len != 4U) {
        return false;
      }
      got.core_temp_centi = rd<std::int32_t>(v);
    }
    else if (key == 0x8011U) {
      if (len != 32U) {
        return false;
      }
      for (std::size_t k = 0U; k < 8U; ++k) {
        got.hms[k] = rd<std::uint32_t>(v + (4U * k));
      }
    }
    off += 4U + len;
  }
  got.seen = true;
  out = got;
  return true;
}
std::uint8_t worst_hms_level(const SensorStatus & s) noexcept
{
  std::uint8_t worst = 0U;
  for (const auto code : s.hms) {
    worst = std::max(worst, static_cast<std::uint8_t>(code & 0xFFU));
  }
  return worst;
}
bool check_stationary_accel_norm(const Vec3d & a, double gamma, double band) noexcept
{
  const double n = norm3(a);
  return n >= 0.0 && std::isfinite(gamma) && band > 0.0 && std::abs(n - gamma) <= band;
}
}  // namespace livox_driver
