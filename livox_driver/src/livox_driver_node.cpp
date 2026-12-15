#include "livox_driver/livox_driver_node.hpp"

#include <arpa/inet.h>
#include <stdlib.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <rclcpp_components/register_node_macro.hpp>
#include <thread>

#include "livox_lidar_api.h"
#include "livox_lidar_def.h"
namespace livox_driver
{
std::atomic<bool> g_sdk_active{false};
static std::uint64_t steady_now_ns() noexcept
{
  const auto ns = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<std::uint64_t>(
    std::chrono::duration_cast<std::chrono::nanoseconds>(ns).count());
}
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
  static void on_status(
    livox_status st, std::uint32_t h, LivoxLidarDiagInternalInfoResponse * r, void * ctx)
  {
    auto * n = static_cast<LivoxDriverNode *>(ctx);
    if (!n || !r || st != kLivoxLidarStatusSuccess || r->ret_code != 0U) {
      return;
    }
    if (const Lock lk(n->mtx_); n->registry_.accepts(h)) {
      // A control frame is at most 1400 bytes (vendor protocol) and the SDK receive buffer is
      // 8192 bytes, so this bound stays inside the allocation; the SDK gives no payload length.
      static_cast<void>(parse_sensor_status(r->data, 1400U, r->param_num, n->health_.sensor));
    }
  }
  static void on_idle_ack(
    livox_status st, std::uint32_t, LivoxLidarAsyncControlResponse * r, void * ctx)
  {
    if (auto * n = static_cast<LivoxDriverNode *>(ctx);
        n && st == kLivoxLidarStatusSuccess && r && r->ret_code == 0U) {
      n->idle_acked_.store(true);
    }
  }
  static void query_status(LivoxDriverNode * n)
  {
    std::uint32_t h = 0U;
    {
      const Lock lk(n->mtx_);
      if (!n->registry_.has_primary) {
        return;
      }
      h = n->registry_.primary;
    }
    static_cast<void>(QueryLivoxLidarInternalInfo(h, on_status, n));
  }
  // Vendor work states: 0x01 sampling, 0x02 idle. The SDK enum calls 0x02 "WakeUp".
  static void request_idle(LivoxDriverNode * n)
  {
    std::uint32_t h = 0U;
    {
      const Lock lk(n->mtx_);
      if (!n->registry_.has_primary) {
        return;
      }
      h = n->registry_.primary;
    }
    n->shutting_down_.store(true);
    n->idle_acked_.store(false);
    if (SetLivoxLidarWorkMode(h, kLivoxLidarWakeUp, on_idle_ack, n) != kLivoxLidarStatusSuccess) {
      return;
    }
    for (int k = 0; k < 100 && !n->idle_acked_.load(); ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  static void send_cmd(LivoxDriverNode * n, std::uint32_t h, std::size_t idx)
  {
    if (n->shutting_down_.load()) {
      return;  // the sensor is being set to idle; never send it back to sampling
    }
    if (const Lock lk(n->mtx_); !n->registry_.accepts(h) || !n->handshake_.begin(idx)) {
      return;
    }
    livox_status st = kLivoxLidarStatusFailure;
    if (idx == 0U) {
      st = SetLivoxLidarPclDataType(h, kLivoxLidarSphericalCoordinateData, on_ack<0U>, n);
    }
    else if (idx == 1U) {
      st = SetLivoxLidarWorkMode(h, kLivoxLidarNormal, on_ack<1U>, n);
    }
    else if (idx == 2U) {
      st = EnableLivoxLidarImuData(h, on_ack<2U>, n);
    }
    else if (idx == 3U) {
      st = SetLivoxLidarScanPattern(
        h, static_cast<LivoxLidarScanPattern>(n->scan_pattern_), on_ack<3U>, n);
    }
    else if (idx == 4U) {
      st = SetLivoxLidarDualEmit(h, n->dual_emit_ != 0, on_ack<4U>, n);
    }
    if (st != kLivoxLidarStatusSuccess) {
      on_result(n, h, idx, st, nullptr);
    }
  }
  static void on_result(
    LivoxDriverNode * n, std::uint32_t h, std::size_t idx, livox_status st,
    const LivoxLidarAsyncControlResponse * r)
  {
    auto ack = ConfigHandshake::Ack::kIgnored;
    if (const Lock lk(n->mtx_); n->registry_.accepts(h)) {
      const bool ok = st == kLivoxLidarStatusSuccess && r && r->ret_code == 0U;
      ack = n->handshake_.on_ack(idx, ok, st == kLivoxLidarStatusTimeout);
    }
    if (ack == ConfigHandshake::Ack::kRetry) {
      send_cmd(n, h, idx);
    }
  }
  template <std::size_t I>
  static void on_ack(livox_status st, std::uint32_t h, LivoxLidarAsyncControlResponse * r, void * c)
  {
    if (auto * n = static_cast<LivoxDriverNode *>(c)) {
      on_result(n, h, I, st, r);
    }
  }
  template <bool IsImu>
  static void on_data(std::uint32_t h, std::uint8_t dev, LivoxLidarEthernetPacket * p, void * ctx)
  {
    auto * n = static_cast<LivoxDriverNode *>(ctx);
    if (!p || !n || dev != kLivoxLidarTypeMid360s || p->length > 8192U) {
      return;
    }
    if (const Lock lk(n->mtx_); !n->registry_.accepts(h) || (!IsImu && !n->handshake_.ready())) {
      n->builder_.pending_break = n->builder_.pending_break || (!IsImu && n->registry_.accepts(h));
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
    std::uint8_t mask = 0U;
    {
      const Lock lk(n->mtx_);
      if (!n->registry_.observe(h, sn)) {
        if (!n->registry_.has_primary) {
          n->health_.serial.clear();
          n->health_.last_pt_steady_ns = n->health_.last_imu_steady_ns = 0U;
          n->handshake_.reset(n->cmd_mask_);
        }
        return;
      }
      n->health_.serial = sn;
      n->health_.last_pt_steady_ns = n->health_.last_imu_steady_ns = 0U;
      n->builder_.tracker = {};
      n->builder_.pending_break = true;
      mask = n->cmd_mask_;
      n->handshake_.reset(mask);
    }
    for (std::size_t k = 0U; k < ConfigHandshake::kMaxCmds; ++k) {
      if (((mask >> k) & 1U) != 0U) {
        send_cmd(n, h, k);
      }
    }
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
DiagArr build_health_msg(
  const DriverHealth & h, const rclcpp::Time & stamp, std::uint64_t now_ns, std::uint64_t stale_ns)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  auto old = [&](std::uint64_t t) { return !t || now_ns < t || now_ns - t > stale_ns; };
  const bool stale = now_ns > 0U && (old(h.last_pt_steady_ns) || old(h.last_imu_steady_ns));
  const std::pair<bool, const char *> errs[] = {
    {!h.unit_verified && h.accel_unit_faults > 0U, "accel_unit_fault"},
    {h.sdk_error, "sdk_error"},
    {h.multi_device_fault, "multi_device_fault"},
    {h.config_failed, "config_failed"}};
  const std::pair<bool, const char *> warns[] = {
    {!h.config_ready, "configuring"},
    {!h.ptp_locked, "no_ptp"},
    {stale, "stale"},
    {h.udp_breaks > 0U || h.wrong_type_pkts > 0U, "udp_gap"}};
  DiagArr arr;
  arr.header.stamp = stamp;
  auto & st = arr.status.emplace_back();
  st.set__name("livox_driver").set__hardware_id(h.serial).set__message("ok").set__level(DS::OK);
  for (const auto & [on, txt] : warns) {
    if (on) {
      st.set__message(txt).set__level(DS::WARN);
      break;
    }
  }
  for (const auto & [on, txt] : errs) {
    if (on) {
      st.set__message(txt).set__level(DS::ERROR);
      break;
    }
  }
  const auto hms_level = worst_hms_level(h.sensor);
  const bool sensor_fault = h.sensor.work_state == 0x04U || hms_level >= 3U;
  if (sensor_fault && st.level != DS::ERROR) {
    st.set__message("sensor_fault").set__level(DS::ERROR);
  }
  else if (hms_level == 2U && st.level == DS::OK) {
    st.set__message("sensor_warning").set__level(DS::WARN);
  }
  auto add = [&](const char * k, auto v) { st.values.emplace_back().set__key(k).set__value(v); };
  add("sensor_status_seen", h.sensor.seen ? "true" : "false");
  add("work_state", std::to_string(h.sensor.work_state));
  add(
    "core_temp_c", h.sensor.core_temp_centi == kTempUnknown
                     ? "unknown"
                     : std::to_string(static_cast<double>(h.sensor.core_temp_centi) / 100.0));
  std::string hms_text;
  for (const auto code : h.sensor.hms) {
    hms_text += code != 0U ? (hms_text.empty() ? "" : ",") + std::to_string(code) : "";
  }
  add("hms_codes", hms_text);
  add("ptp_locked", h.ptp_locked ? "true" : "false");
  add("stale", stale ? "true" : "false");
  add("config_ready", h.config_ready ? "true" : "false");
  const std::pair<const char *, std::uint64_t> kv[] = {
    {"point_packets", h.point_packets},
    {"imu_packets", h.imu_packets},
    {"udp_breaks", h.udp_breaks},
    {"dropped_non_ptp", h.dropped_non_ptp_pts + h.dropped_non_ptp_imu},
    {"wrong_type_pkts", h.wrong_type_pkts},
    {"scan_overflows", h.scan_overflows},
    {"accel_unit_faults", h.accel_unit_faults}};
  for (const auto & [k, v] : kv) {
    add(k, std::to_string(v));
  }
  return arr;
}
std::string host_config_json(const std::string & host_ip)
{
  in_addr addr{};
  if (inet_pton(AF_INET, host_ip.c_str(), &addr) != 1) {
    return {};
  }
  return R"({"Mid360s":{"lidar_net_info":{"cmd_data_port":56100,"push_msg_port":56200,)"
         R"("point_data_port":56300,"imu_data_port":56400,"log_data_port":56500},)"
         R"("host_net_info":[{"host_ip":")" +
         host_ip +
         R"(","multicast_ip":"224.1.1.5",)"
         R"("cmd_data_port":56101,"push_msg_port":56201,"point_data_port":56301,)"
         R"("imu_data_port":56401,"log_data_port":56501}]}})";
}
LivoxDriverNode::LivoxDriverNode(const rclcpp::NodeOptions & opts)
: rclcpp::Node("livox_driver", opts)
{
  auto dp = [&](const char * k, auto v) { return declare_parameter(k, v); };
  const auto cfg = dp("config_path", std::string{});
  const auto host_ip = dp("host_ip", std::string{});
  registry_.primary_serial = dp("primary_serial", std::string{});
  lidar_frame_id_ = dp("lidar_frame_id", std::string{"livox_lidar"});
  imu_frame_id_ = dp("imu_frame_id", std::string{"livox_imu"});
  scan_pattern_ = static_cast<int>(dp("scan_pattern", -1));
  dual_emit_ = static_cast<int>(dp("dual_emit", -1));
  const bool pat_bad =
    scan_pattern_ < -1 || scan_pattern_ > 0;  // vendor: only non-repetitive (0) is supported
  const bool dual_bad = dual_emit_ < -1 || dual_emit_ > 1;
  cmd_mask_ = static_cast<std::uint8_t>(
    ConfigHandshake::kCoreMask | (scan_pattern_ >= 0 ? (1U << 3U) : 0U) |
    (dual_emit_ >= 0 ? (1U << 4U) : 0U));
  const double ms = dp("scan_period_ms", 100.0);
  builder_.period_ns = (ms > 0 && ms <= 4294) ? static_cast<std::uint64_t>(ms * 1e6) : 100000000ULL;
  const auto max_pts = static_cast<std::int64_t>(
    dp("scan_max_points", static_cast<std::int64_t>(kDefaultScanMaxPoints)));
  builder_.max_points = max_pts > 0 ? static_cast<std::size_t>(max_pts) : kDefaultScanMaxPoints;
  const double stale_ms = dp("stale_timeout_ms", params::kLivoxStaleTimeout.value * 1e3);
  stale_ns_ = (stale_ms > 0 && stale_ms <= 6e4) ? static_cast<std::uint64_t>(stale_ms * 1e6)
                                                : kDefaultStaleNs;
  gamma_mps2_ = dp("gamma_mps2", kStdGravityMps2);
  accel_band_mps2_ = dp("accel_unit_band_mps2", kDefaultAccelBandMps2);
  health_.unit_verified = !dp("verify_unit_on_startup", true);
  pub_points_ = create_publisher<Cloud2>("/livox/points", rclcpp::SensorDataQoS());
  pub_imu_ = create_publisher<ImuMsg>("/livox/imu", rclcpp::SensorDataQoS());
  pub_health_ = create_publisher<DiagArr>("/livox/health", rclcpp::QoS(10).reliable());
  auto tick = [this]() {
    if (sdk_started_) {
      SdkBridge::query_status(this);
    }
    pub_health_->publish(build_health_msg(health_snapshot(), now(), steady_now_ns(), stale_ns_));
  };
  health_timer_ = create_wall_timer(std::chrono::seconds(1), tick);
  if (pat_bad || dual_bad) {
    handshake_.failed = true;
    return;
  }
  const bool want_sdk = !cfg.empty() || !host_ip.empty();
  DisableLivoxSdkConsoleLogger();
  if (bool e = false; want_sdk && !g_sdk_active.compare_exchange_strong(e, true)) {
    health_.sdk_error = true;
  }
  else if (want_sdk) {
    handshake_.reset(cmd_mask_);
    SdkBridge::set_sdk(this);
    // The SDK quick start (`LivoxLidarSdkInit(nullptr, ip)`) leaves its framework config null and
    // crashes on the first sensor packet, so a host IP is turned into the same JSON config.
    std::string tmp_cfg, cfg_path = cfg;
    if (cfg_path.empty()) {
      const auto json = host_config_json(host_ip);
      std::string name = (std::filesystem::temp_directory_path() / "livox_driver_XXXXXX").string();
      if (const int fd = json.empty() ? -1 : ::mkstemp(name.data()); fd >= 0) {
        const bool wrote =
          ::write(fd, json.data(), json.size()) == static_cast<ssize_t>(json.size());
        const bool closed = ::close(fd) == 0;
        tmp_cfg = name;
        if (wrote && closed) {
          cfg_path = name;
        }
      }
    }
    const bool init_ok = !cfg_path.empty() && LivoxLidarSdkInit(cfg_path.c_str());
    if (!tmp_cfg.empty()) {
      std::error_code ec;
      std::filesystem::remove(tmp_cfg, ec);  // only a file this call created
    }
    if (!(sdk_started_ = init_ok && LivoxLidarSdkStart())) {
      SdkBridge::set_sdk(nullptr);
      health_.sdk_error = true;
    }
  }
}
LivoxDriverNode::~LivoxDriverNode()
{
  if (sdk_started_) {
    SdkBridge::request_idle(this);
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
    if (pkt.status == DecodeStatus::kOk && pkt.data_type != 3U) {  // 3 = Livox spherical type
      ++health_.wrong_type_pkts;
      builder_.pending_break = true;
      return;
    }
    health_.ptp_locked = (pkt.status == DecodeStatus::kOk) ? pkt.ptp_valid : health_.ptp_locked;
    health_.dropped_non_ptp_pts += builder_.push(pkt, batches);
    health_.udp_breaks = builder_.udp_breaks;
    health_.scan_overflows = builder_.scan_overflows;
    health_.last_pt_steady_ns =
      (builder_.last_push_accepted > 0U) ? steady_now_ns() : health_.last_pt_steady_ns;
  }
  for (const auto & b : batches) {
    pub_points_->publish(build_pointcloud2_msg(b, lidar_frame_id_));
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
    health_.last_imu_steady_ns = pub ? steady_now_ns() : health_.last_imu_steady_ns;
  }
  if (pub) {
    pub_imu_->publish(build_imu_msg(pkt, imu_frame_id_));
  }
}
}  // namespace livox_driver
RCLCPP_COMPONENTS_REGISTER_NODE(livox_driver::LivoxDriverNode)
