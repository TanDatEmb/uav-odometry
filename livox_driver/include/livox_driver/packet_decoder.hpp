// Mid-360S UDP decoder (spherical, Cartesian high/low, IMU, PTP-only, SI units; L0, F2).
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
namespace livox_driver
{
using Vec3d = std::array<double, 3>;
inline constexpr std::uint8_t kFlagNoReturn = 0x01U, kFlagUdpGap = 0x02U, kFlagInvalidAngle = 0x04U;
inline constexpr double kStdGravityMps2 = 9.80665, kDefaultAccelBandMps2 = 1.0,
                        kDefaultStillGyroMax = 0.02;  // M15 accel_unit_band, still_gyro_max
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
[[nodiscard]] Vec3d convert_imu_accel_mps2(const Vec3d & g) noexcept;
[[nodiscard]] bool check_stationary_accel_norm(const Vec3d & a, double gamma, double band) noexcept;
[[nodiscard]] bool is_imu_still(const Vec3d & gyro, double max_radps) noexcept;
}  // namespace livox_driver
