// Trivially-copyable ICD structs and health snapshot (ICD §625-628, M16, rule 10/20).
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "odom_core/types/frames.hpp"
#include "odom_core/types/timestamps.hpp"
namespace uav_odom::types
{
inline constexpr std::size_t kPoseDof = 6U, kInfoMatSize = kPoseDof * kPoseDof,
                             kMaxScanPoints = 24000U;
enum class LidarQuality : std::uint8_t
{
  kBlind = 0U,
  kDegraded = 1U,
  kGood = 2U
};
enum class LidarModeState : std::uint8_t
{
  kBootstrap = 0U,
  kMaintain = 1U,
  kBlind = 2U,
  kProbation = 3U
};
enum class LidarAckStatus : std::uint8_t
{
  kAck = 0U,
  kNackStale = 1U,
  kNackChi2 = 2U,
  kNackIsolated = 3U,
  kNackMapCleared = 4U
};
struct ImuSample
{
  CoreTimeNs t_sample_ns{}, t_rx_ns{};
  Vec3<FrameI> w_i_in_i_radps{}, a_i_in_i_mps2{};
  double dt_s{0.0}, fs_gyro_radps{0.0}, fs_accel_mps2{0.0};
  std::array<bool, kVec3Dim> clip_axis{false, false, false};
};
struct ScanPoint
{
  float range_m{0.0F}, azimuth_rad{0.0F}, elevation_rad{0.0F};
  std::int32_t t_off_ns{0};
  std::uint8_t reflectivity{0U}, tag{0U}, flags{0U};
};
struct ScanFrame
{
  std::uint64_t scan_id{0U};
  CoreTimeNs t_start_ns{}, t_end_ns{}, t_rx_ns{};
  std::uint32_t point_count{0U};
  bool udp_gap{false};
  std::array<ScanPoint, kMaxScanPoints> points{};
};
struct LidarInfoPacket
{
  std::uint64_t scan_id{0U};
  CoreTimeNs t_end_ns{};
  std::array<double, kInfoMatSize> lambda_mat{};
  std::array<double, kPoseDof> eta_vec{}, alpha{};
  Transform<FrameO, FrameI> t_o_from_i_lin{};
  std::uint32_t n_inliers{0U};
  double residual_scale_s{0.0};
  std::uint8_t quality_mask{0U};
  LidarQuality scene_quality{LidarQuality::kBlind};
};
struct LidarPosteriorAck
{
  std::uint64_t scan_id{0U};
  CoreTimeNs t_end_ns{};
  Transform<FrameO, FrameI> t_o_from_i_post{};
  LidarAckStatus status{LidarAckStatus::kNackStale};
};
struct HealthSnapshot
{
  CoreTimeNs t_pub_ns{};
  std::uint32_t health_bits{0U}, r_lim_leak_count{0U}, log_drop_count{0U};
  LidarModeState lidar_mode{LidarModeState::kBootstrap};
  LidarQuality lidar_quality{LidarQuality::kBlind};
  double ptp_offset_ms{0.0}, timesync_offset_ms{0.0}, t2_p99_ms{0.0};
  std::uint16_t incident_count{0U};
};
}  // namespace uav_odom::types
