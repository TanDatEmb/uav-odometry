#include "livox_driver/livox_driver_node.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <rclcpp_components/register_node_macro.hpp>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"
namespace livox_driver
{
std::atomic<bool> g_sdk_active{false};
static_assert(offsetof(DecodedPoint, elevation_rad) == 20U && offsetof(DecodedPoint, flags) == 34U);
struct SdkBridge
{
  static void set_sdk(LivoxDriverNode * n)
  {
    if (!n) {
      LivoxLidarSdkUninit();
    }
    SetLivoxLidarPointCloudCallBack(n ? on_data<false> : nullptr, n);
    SetLivoxLidarImuDataCallback(n ? on_data<true> : nullptr, n);
    SetLivoxLidarInfoChangeCallback(n ? on_info : nullptr, n);
    g_sdk_active.store(n != nullptr);
  }
  template <bool IsImu>
  static void on_data(std::uint32_t h, std::uint8_t dev, LivoxLidarEthernetPacket * p, void * ctx)
  {
    auto * n = static_cast<LivoxDriverNode *>(ctx);
    if (!p || !n || dev != kLivoxLidarTypeMid360s || p->length > 8192U) {
      return;
    }
    if (const Lock lk(n->mtx_);
        n->primary_handle_ ? (*n->primary_handle_ != h) : !n->primary_serial_.empty()) {
      return;
    }
    const auto * r = reinterpret_cast<const std::uint8_t *>(p);
    IsImu ? n->ingest_imu_packet(r, p->length) : n->ingest_point_packet(r, p->length);
  }
  static void on_info(std::uint32_t h, const LivoxLidarInfo * i, void * ctx)
  {
    auto * n = static_cast<LivoxDriverNode *>(ctx);
    if (!i || !n || i->dev_type != kLivoxLidarTypeMid360s) {
      return;
    }
    const std::string sn(i->sn, strnlen(i->sn, sizeof(i->sn)));
    {
      const Lock lk(n->mtx_);
      if (!n->primary_serial_.empty() && n->primary_serial_ != sn) {
        return;
      }
      n->primary_handle_ = h;
      n->health_.serial = sn;
      n->builder_.tracker = {};
      n->builder_.pending_break = true;
    }
    SetLivoxLidarPclDataType(h, kLivoxLidarSphericalCoordinateData, nullptr, nullptr);
    SetLivoxLidarWorkMode(h, kLivoxLidarNormal, nullptr, nullptr);
    EnableLivoxLidarImuData(h, nullptr, nullptr);
  }
};
Cloud2 build_pointcloud2_msg(const ScanBatch & batch, const std::string & frame_id)
{
  static const char * const kN[10] = {
    "x", "y", "z", "range", "azimuth", "elevation", "t_ns", "reflectivity", "tag", "flags"};
  static constexpr std::uint32_t kO[10] = {0U, 4U, 8U, 12U, 16U, 20U, 24U, 28U, 29U, 30U};
  static constexpr std::uint8_t kT[10] = {7U, 7U, 7U, 7U, 7U, 7U, 6U, 2U, 2U, 2U};  // F32,U32,U8
  const auto w = static_cast<std::uint32_t>(batch.points.size());
  Cloud2 m;
  m.header.set__frame_id(frame_id).set__stamp(
    rclcpp::Time(static_cast<std::int64_t>(batch.t_start_ns)));
  m.set__height(1U).set__width(w).set__is_dense(true).set__point_step(32U).set__row_step(w * 32U);
  m.fields.resize(10U);
  for (std::size_t i = 0U; i < 10U; ++i) {
    m.fields[i].set__name(kN[i]).set__offset(kO[i]).set__datatype(kT[i]).set__count(1U);
  }
  m.data.resize(m.row_step, 0U);
  auto * d = m.data.data();
  for (const auto & p : batch.points) {
    const auto dt = p.timestamp_ns > batch.t_start_ns ? p.timestamp_ns - batch.t_start_ns : 0ULL;
    const auto off = dt > 0xFFFFFFFFULL ? 0xFFFFFFFFU : static_cast<std::uint32_t>(dt);
    std::memcpy(d, &p.x_m, 24U);
    std::memcpy(d + 24U, &off, 4U);
    std::memcpy(d + 28U, &p.reflectivity, 3U);
    d += 32U;
  }
  return m;
}
ImuMsg build_imu_msg(const DecodedImuPacket & pkt, const std::string & frame_id)
{
  const Vec3d a = convert_imu_accel_mps2(pkt.accel_flu_g), &w = pkt.gyro_flu_radps;
  ImuMsg m;
  m.header.frame_id = frame_id;
  m.header.stamp = rclcpp::Time(static_cast<std::int64_t>(pkt.timestamp_ns));
  m.angular_velocity.set__x(w[0]).set__y(w[1]).set__z(w[2]);
  m.linear_acceleration.set__x(a[0]).set__y(a[1]).set__z(a[2]);
  m.orientation_covariance[0] = -1.0;
  return m;
}
DiagArr build_health_msg(const DriverHealth & h, const rclcpp::Time & stamp)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  DiagArr arr;
  arr.header.stamp = stamp;
  auto & st = arr.status.emplace_back();
  st.set__name("livox_driver").set__hardware_id(h.serial);
  const bool ue = !h.unit_verified && (h.accel_unit_faults > 0U);
  st.level =
    (ue || h.sdk_error) ? DS::ERROR : ((!h.ptp_locked || h.udp_breaks) ? DS::WARN : DS::OK);
  st.message = ue            ? "accel_unit_fault"
               : h.sdk_error ? "sdk_error"
                             : (!h.ptp_locked ? "no_ptp" : (h.udp_breaks ? "udp_gap" : "ok"));
  auto add = [&](const char * k, auto v) { st.values.emplace_back().set__key(k).set__value(v); };
  add("ptp_locked", h.ptp_locked ? "true" : "false");
  add("point_packets", std::to_string(h.point_packets));
  add("imu_packets", std::to_string(h.imu_packets));
  add("udp_breaks", std::to_string(h.udp_breaks));
  add("dropped_non_ptp", std::to_string(h.dropped_non_ptp_pts + h.dropped_non_ptp_imu));
  add("accel_unit_faults", std::to_string(h.accel_unit_faults));
  return arr;
}
LivoxDriverNode::LivoxDriverNode(const rclcpp::NodeOptions & opts)
: rclcpp::Node("livox_driver", opts)
{
  auto dp = [&](const char * k, auto v) { return declare_parameter(k, v); };
  const auto cfg = dp("config_path", std::string{});
  primary_serial_ = dp("primary_serial", std::string{});
  const double ms = dp("scan_period_ms", 100.0);
  builder_.period_ns = (ms > 0 && ms <= 4294) ? static_cast<std::uint64_t>(ms * 1e6) : 100000000ULL;
  gamma_mps2_ = dp("gamma_mps2", kStdGravityMps2);
  accel_band_mps2_ = dp("accel_unit_band_mps2", kDefaultAccelBandMps2);
  health_.unit_verified = !dp("verify_unit_on_startup", true);
  pub_points_ = create_publisher<Cloud2>("/livox/points", rclcpp::SensorDataQoS());
  pub_imu_ = create_publisher<ImuMsg>("/livox/imu", rclcpp::SensorDataQoS());
  pub_health_ = create_publisher<DiagArr>("/livox/health", rclcpp::QoS(10).reliable());
  auto tick = [this]() { pub_health_->publish(build_health_msg(health_snapshot(), now())); };
  health_timer_ = create_wall_timer(std::chrono::seconds(1), tick);
  DisableLivoxSdkConsoleLogger();
  if (bool e = false; !cfg.empty() && !g_sdk_active.compare_exchange_strong(e, true)) {
    health_.sdk_error = true;
  }
  else if (!cfg.empty()) {
    SdkBridge::set_sdk(this);
    if (!(sdk_started_ = LivoxLidarSdkInit(cfg.c_str()) && LivoxLidarSdkStart())) {
      SdkBridge::set_sdk(nullptr);
      health_.sdk_error = true;
    }
  }
}
LivoxDriverNode::~LivoxDriverNode()
{
  if (sdk_started_) {
    SdkBridge::set_sdk(nullptr);
  }
}
void LivoxDriverNode::ingest_point_packet(const std::uint8_t * data, std::size_t size)
{
  const auto pkt = decode_point_packet(data, size);
  std::vector<ScanBatch> batches;
  {
    const Lock lk(mtx_);
    ++health_.point_packets;
    health_.ptp_locked = (pkt.status == DecodeStatus::kOk) ? pkt.ptp_valid : health_.ptp_locked;
    health_.dropped_non_ptp_pts += builder_.push(pkt, batches);
    health_.udp_breaks = builder_.udp_breaks;
  }
  for (const auto & b : batches) {
    pub_points_->publish(build_pointcloud2_msg(b, "livox_lidar"));
  }
}
void LivoxDriverNode::ingest_imu_packet(const std::uint8_t * data, std::size_t size)
{
  const auto pkt = decode_imu_packet(data, size);
  if (!pkt.layout_ok) {
    return;
  }
  const bool ok = pkt.ptp_valid && pkt.values_finite,
             in = ok && check_stationary_accel_norm(
                          convert_imu_accel_mps2(pkt.accel_flu_g), gamma_mps2_, accel_band_mps2_);
  bool pub = false;
  {
    const Lock lk(mtx_);
    health_.dropped_non_ptp_imu += pkt.ptp_valid ? 0U : 1U;
    health_.imu_packets += pkt.ptp_valid ? 1U : 0U;
    health_.ptp_locked = pkt.ptp_valid;
    health_.accel_unit_faults += (ok && !health_.unit_verified && !in) ? 1U : 0U;
    health_.unit_verified = health_.unit_verified || in;
    pub = ok && health_.unit_verified;
  }
  if (pub) {
    pub_imu_->publish(build_imu_msg(pkt, "livox_imu"));
  }
}
}  // namespace livox_driver
RCLCPP_COMPONENTS_REGISTER_NODE(livox_driver::LivoxDriverNode)
