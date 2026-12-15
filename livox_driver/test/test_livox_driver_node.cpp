// ROS 2 node, ICD message layout, hidden-spdlog link and must-fail tests (WP-M0-04).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

#include "livox_driver/livox_driver_node.hpp"

namespace
{

using namespace livox_driver;

constexpr std::uint64_t kPtpNs = 1'795'000'000'123'456'789ULL;

TEST(LivoxDriverNodeTest, PointCloud2HasTenIcdFields)
{
  ScanBatch batch;
  batch.t_start_ns = kPtpNs;
  batch.udp_gap = true;
  DecodedPoint p0{};
  p0.x_m = 2.0F;
  p0.y_m = -1.0F;
  p0.z_m = 0.5F;
  p0.range_m = std::sqrt(5.25F);
  p0.azimuth_rad = -0.4636476F;
  p0.elevation_rad = 0.2199879F;
  p0.timestamp_ns = kPtpNs;
  p0.reflectivity = 80U;
  p0.tag = 1U;
  p0.flags = kFlagUdpGap;
  DecodedPoint p1{};
  p1.range_m = 0.0F;
  p1.azimuth_rad = 1.0F;
  p1.elevation_rad = 0.2F;
  p1.timestamp_ns = kPtpNs + 5'000ULL;
  p1.flags = kFlagNoReturn;
  batch.points = {p0, p1};

  const auto msg = build_pointcloud2_msg(batch, "livox_lidar");
  EXPECT_EQ(msg.header.frame_id, "livox_lidar");
  EXPECT_EQ(msg.header.stamp.sec, static_cast<std::int32_t>(kPtpNs / 1'000'000'000ULL));
  EXPECT_EQ(msg.header.stamp.nanosec, static_cast<std::uint32_t>(kPtpNs % 1'000'000'000ULL));
  EXPECT_EQ(msg.width, 2U);
  EXPECT_EQ(msg.point_step, 32U);
  ASSERT_EQ(msg.fields.size(), 10U);
  const std::vector<std::string> expected = {
    "x", "y", "z", "range", "azimuth", "elevation", "t_ns", "reflectivity", "tag", "flags"};
  for (std::size_t i = 0U; i < expected.size(); ++i) {
    EXPECT_EQ(msg.fields[i].name, expected[i]);
  }
  std::uint32_t t_off = 0U;
  std::memcpy(&t_off, msg.data.data() + 32U + 24U, sizeof(t_off));
  EXPECT_EQ(t_off, 5'000U);
  EXPECT_EQ(msg.data[32U + 30U], kFlagNoReturn);
  EXPECT_EQ(msg.data[30U], kFlagUdpGap);
}

TEST(LivoxDriverNodeTest, ImuMessageConvertsGToMps2Once)
{
  DecodedImuPacket raw{};
  raw.layout_ok = true;
  raw.ptp_valid = true;
  raw.values_finite = true;
  raw.timestamp_ns = kPtpNs;
  raw.gyro_flu_radps = {0.01, -0.02, 0.03};
  raw.accel_flu_g = {0.0, 0.0, 1.0};

  const auto msg = build_imu_msg(raw, "livox_imu");
  EXPECT_EQ(msg.header.frame_id, "livox_imu");
  EXPECT_DOUBLE_EQ(msg.angular_velocity.x, 0.01);
  EXPECT_NEAR(msg.linear_acceleration.z, kStdGravityMps2, 1e-6);
  EXPECT_DOUBLE_EQ(msg.orientation_covariance[0], -1.0);
}

TEST(LivoxDriverNodeTest, HealthFlagsStaleAndDeviceFaults)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  constexpr std::uint64_t kT0 = 1'000'000'000ULL, kStale = 500'000'000ULL;
  DriverHealth h;
  h.ptp_locked = true;
  h.config_ready = true;
  h.last_pt_steady_ns = h.last_imu_steady_ns = kT0;
  auto level = [&](const DriverHealth & x, std::uint64_t now) {
    return build_health_msg(x, rclcpp::Time(0), now, kStale).status[0];
  };
  EXPECT_EQ(level(h, kT0 + 400'000'000ULL).level, DS::OK);
  // Must-fail: both streams silent for > 500 ms -> WARN stale (cable pulled).
  EXPECT_EQ(level(h, kT0 + 600'000'000ULL).level, DS::WARN);
  EXPECT_EQ(level(h, kT0 + 600'000'000ULL).message, "stale");
  // Must-fail: one stream silent (IMU never seen) is also stale.
  auto no_imu = h;
  no_imu.last_imu_steady_ns = 0U;
  EXPECT_EQ(level(no_imu, kT0 + 100'000'000ULL).message, "stale");
  // Must-fail: two lidars without a configured primary serial -> ERROR.
  auto two = h;
  two.multi_device_fault = true;
  EXPECT_EQ(level(two, kT0).level, DS::ERROR);
  EXPECT_EQ(level(two, kT0).message, "multi_device_fault");
  // Must-fail: failed SDK2 handshake -> ERROR; still configuring -> WARN.
  auto failed = h;
  failed.config_failed = true;
  failed.config_ready = false;
  EXPECT_EQ(level(failed, kT0).message, "config_failed");
  EXPECT_EQ(level(failed, kT0).level, DS::ERROR);
  auto wait = h;
  wait.config_ready = false;
  EXPECT_EQ(level(wait, kT0).message, "configuring");
}

TEST(LivoxDriverNodeTest, HealthTemperatureAndFaults)
{
  DriverHealth h;
  h.ptp_locked = true;
  h.sensor.seen = true;
  h.sensor.work_state = 0x01U;
  h.sensor.core_temp_centi = 4560;
  auto value = [](const DiagArr & m, const std::string & key) {
    for (const auto & kv : m.status[0].values) {
      if (kv.key == key) {
        return kv.value;
      }
    }
    return std::string("<missing>");
  };
  rclcpp::Time t(0, 0, RCL_ROS_TIME);
  auto ok = build_health_msg(h, t);
  EXPECT_EQ(value(ok, "core_temp_c").substr(0, 5), "45.60");
  EXPECT_EQ(value(ok, "work_state"), "1");
  EXPECT_EQ(ok.status[0].level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  h.sensor.hms[0] = 0x01020002U;  // environment temperature slightly high, warning
  EXPECT_EQ(build_health_msg(h, t).status[0].level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  h.sensor.hms[0] = 0x01140003U;  // environment temperature high, error
  auto err = build_health_msg(h, t);
  EXPECT_EQ(err.status[0].level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(value(err, "hms_codes"), std::to_string(0x01140003U));
  h.sensor.hms[0] = 0U;
  h.sensor.work_state = 0x04U;  // sensor error state
  EXPECT_EQ(build_health_msg(h, t).status[0].level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(value(build_health_msg(DriverHealth{}, t), "core_temp_c"), "unknown");
}

TEST(LivoxDriverNodeTest, HostConfigJsonOnlyForDottedIpv4)
{
  const auto json = host_config_json("192.168.1.5");
  EXPECT_NE(json.find(R"("host_ip":"192.168.1.5")"), std::string::npos);
  EXPECT_NE(json.find("\"point_data_port\":56301"), std::string::npos);
  for (const char * bad :
       {"", "abc", "1.2.3", "1.2.3.4.5", "1.1.1.1\",\"x", "192.168.1.5 ", "...", ".1.2.3", "1..2.3",
        "999.1.1.1", "1234.5.6.7"}) {
    EXPECT_TRUE(host_config_json(bad).empty()) << bad;
  }
}

TEST(LivoxDriverNodeTest, NodeInitHiddenSpdlogAndGuards)
{
  // Proves linking liblivox_lidar_sdk_static.a with -Wl,--exclude-libs does not crash rclcpp::init.
  int argc = 0;
  char ** argv = nullptr;
  if (!rclcpp::ok()) {
    rclcpp::init(argc, argv);
  }
  rclcpp::NodeOptions opts;
  opts.use_intra_process_comms(true);
  auto node = std::make_shared<LivoxDriverNode>(opts);

  std::vector<sensor_msgs::msg::Imu> rx_imu;
  auto sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(
    "/livox/imu", rclcpp::SensorDataQoS(),
    [&](const sensor_msgs::msg::Imu::SharedPtr msg) { rx_imu.push_back(*msg); });

  // Valid stationary PTP IMU (1g -> 9.80665 m/s^2) verifies startup unit scale and publishes.
  std::vector<std::uint8_t> good_imu(60U, 0U);
  good_imu[1U] = 60U;
  good_imu[10U] = 0U;
  good_imu[11U] = 1U;
  std::memcpy(good_imu.data() + 28U, &kPtpNs, sizeof(kPtpNs));
  const float one_g = 1.0F;
  std::memcpy(good_imu.data() + 36U + 20U, &one_g, sizeof(one_g));
  node->ingest_imu_packet(good_imu.data(), good_imu.size());
  rclcpp::spin_some(node);
  ASSERT_EQ(rx_imu.size(), 1U);
  EXPECT_NEAR(rx_imu[0].linear_acceleration.z, kStdGravityMps2, 1e-5);
  EXPECT_TRUE(node->health_snapshot().unit_verified);
  EXPECT_EQ(node->health_snapshot().accel_unit_faults, 0U);

  // Level vertical climb (omega = 0, a = 1.25g = 12.26 m/s^2) AFTER startup check MUST publish!
  auto climb_imu = good_imu;
  const float climb_g = 1.25F;
  std::memcpy(climb_imu.data() + 36U + 20U, &climb_g, sizeof(climb_g));
  node->ingest_imu_packet(climb_imu.data(), climb_imu.size());
  rclcpp::spin_some(node);
  ASSERT_EQ(rx_imu.size(), 2U);
  EXPECT_NEAR(rx_imu[1].linear_acceleration.z, 1.25 * kStdGravityMps2, 1e-4);
  EXPECT_EQ(node->health_snapshot().accel_unit_faults, 0U);

  // Must-fail: non-PTP IMU packet is dropped and clears ptp_locked!
  auto bad_ptp = good_imu;
  bad_ptp[11U] = 0U;
  node->ingest_imu_packet(bad_ptp.data(), bad_ptp.size());
  rclcpp::spin_some(node);
  EXPECT_EQ(rx_imu.size(), 2U);
  EXPECT_EQ(node->health_snapshot().dropped_non_ptp_imu, 1U);
  EXPECT_FALSE(node->health_snapshot().ptp_locked);

  // Must-fail: fresh node receiving raw-g scale fault (0.102g -> 1.0 m/s^2) at startup blocks
  // publication and sets /livox/health to ERROR!
  auto bad_g = good_imu;
  const float unscaled_g = 0.102F;
  std::memcpy(bad_g.data() + 36U + 20U, &unscaled_g, sizeof(unscaled_g));
  rclcpp::NodeOptions bad_opts;
  bad_opts.parameter_overrides({rclcpp::Parameter("scan_period_ms", 5000.0)});
  auto bad_node = std::make_shared<LivoxDriverNode>(bad_opts);
  bad_node->ingest_imu_packet(bad_g.data(), bad_g.size());
  rclcpp::spin_some(bad_node);
  EXPECT_EQ(rx_imu.size(), 2U);
  EXPECT_FALSE(bad_node->health_snapshot().unit_verified);
  EXPECT_EQ(bad_node->health_snapshot().accel_unit_faults, 1U);
  EXPECT_EQ(
    build_health_msg(bad_node->health_snapshot(), bad_node->now()).status[0].level,
    diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  // Also verify scan_period_ms=5000.0 (> 4294 ms UINT32 cap) fell back to 100 ms (emits at +150ms).
  std::vector<sensor_msgs::msg::PointCloud2> rx_pts;
  auto sub_pts = bad_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/livox/points", rclcpp::SensorDataQoS(),
    [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { rx_pts.push_back(*msg); });
  auto make_pt_pkt = [](std::uint16_t cnt, std::uint64_t ts) {
    std::vector<std::uint8_t> b(46U, 0U);
    const std::uint16_t len = 46U, iv = 20U, n = 1U, th = 9000U;
    const std::uint32_t d = 1000U;
    std::memcpy(b.data() + 1U, &len, 2U);
    std::memcpy(b.data() + 3U, &iv, 2U);
    std::memcpy(b.data() + 5U, &n, 2U);
    std::memcpy(b.data() + 7U, &cnt, 2U);
    b[10U] = 3U;
    b[11U] = 1U;
    std::memcpy(b.data() + 28U, &ts, 8U);
    std::memcpy(b.data() + 36U, &d, 4U);
    std::memcpy(b.data() + 40U, &th, 2U);
    return b;
  };
  const auto p1 = make_pt_pkt(1U, kPtpNs), p2 = make_pt_pkt(2U, kPtpNs + 150'000'000ULL);
  bad_node->ingest_point_packet(p1.data(), p1.size());
  bad_node->ingest_point_packet(p2.data(), p2.size());
  rclcpp::spin_some(bad_node);
  ASSERT_EQ(rx_pts.size(), 1U);

  // Must-fail: Cartesian-high packets (data_type 1) while spherical is configured are rejected,
  // counted, never published, and latch a break.
  std::vector<std::uint8_t> cart(50U, 0U);
  const std::uint16_t cart_len = 50U, cart_iv = 20U, cart_n = 1U, cart_cnt = 3U;
  const std::uint64_t cart_ts = kPtpNs + 400'000'000ULL;
  std::memcpy(cart.data() + 1U, &cart_len, 2U);
  std::memcpy(cart.data() + 3U, &cart_iv, 2U);
  std::memcpy(cart.data() + 5U, &cart_n, 2U);
  std::memcpy(cart.data() + 7U, &cart_cnt, 2U);
  cart[10U] = 1U;
  cart[11U] = 1U;
  std::memcpy(cart.data() + 28U, &cart_ts, 8U);
  bad_node->ingest_point_packet(cart.data(), cart.size());
  rclcpp::spin_some(bad_node);
  EXPECT_EQ(bad_node->health_snapshot().wrong_type_pkts, 1U);
  EXPECT_EQ(rx_pts.size(), 1U);
  bad_node.reset();

  // Must-fail: second SDK2 node in same process fails closed (sdk_error) without killing node 1!
  const std::string tmp_cfg = "/tmp/livox_driver_singleton_test.json";
  {
    std::ofstream ofs(tmp_cfg);
    ofs << R"({"Mid360s":{"lidar_net_info":{"cmd_data_port":56100,"push_msg_port":56200,)"
        << R"("point_data_port":56300,"imu_data_port":56400,"log_data_port":56500},)"
        << R"("host_net_info":[{"host_ip":"127.0.0.1","multicast_ip":"224.1.1.5",)"
        << R"("cmd_data_port":57101,"push_msg_port":57201,"point_data_port":57301,)"
        << R"("imu_data_port":57401,"log_data_port":57501}]}})";
  }
  rclcpp::NodeOptions sdk_opts;
  sdk_opts.parameter_overrides({rclcpp::Parameter("config_path", tmp_cfg)});
  auto n1 = std::make_shared<LivoxDriverNode>(sdk_opts);
  EXPECT_FALSE(n1->health_snapshot().sdk_error);
  auto n2 = std::make_shared<LivoxDriverNode>(sdk_opts);
  EXPECT_TRUE(n2->health_snapshot().sdk_error);
  EXPECT_EQ(
    build_health_msg(n2->health_snapshot(), n2->now()).status[0].level,
    diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  n2.reset();
  n1.reset();
  // After n1 shuts down cleanly, SDK2 singleton slot is released for a fresh node.
  auto n3 = std::make_shared<LivoxDriverNode>(sdk_opts);
  EXPECT_FALSE(n3->health_snapshot().sdk_error);
  n3.reset();
  std::remove(tmp_cfg.c_str());

  // Zero-JSON host_ip portability: empty config_path + host_ip initiates SDK2 cleanly and guards singleton.
  rclcpp::NodeOptions hip_opts;
  hip_opts.parameter_overrides({
    rclcpp::Parameter("host_ip", std::string("127.0.0.1")),
    rclcpp::Parameter("lidar_frame_id", std::string("mid360s_front_lidar")),
    rclcpp::Parameter("imu_frame_id", std::string("mid360s_front_imu")),
    rclcpp::Parameter("scan_pattern", 0),
    rclcpp::Parameter("dual_emit", 0),
  });
  auto hip_node = std::make_shared<LivoxDriverNode>(hip_opts);
  EXPECT_FALSE(hip_node->health_snapshot().sdk_error);
  EXPECT_FALSE(hip_node->health_snapshot().config_failed);
  auto hip_dup = std::make_shared<LivoxDriverNode>(hip_opts);
  EXPECT_TRUE(hip_dup->health_snapshot().sdk_error);
  hip_dup.reset();
  // Verify custom frame_id overrides appear on published PointCloud2 and Imu messages.
  std::vector<sensor_msgs::msg::PointCloud2> rx_hip_pts;
  std::vector<sensor_msgs::msg::Imu> rx_hip_imu;
  auto sub_hip_pts = hip_node->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/livox/points", rclcpp::SensorDataQoS(),
    [&](const sensor_msgs::msg::PointCloud2::SharedPtr msg) { rx_hip_pts.push_back(*msg); });
  auto sub_hip_imu = hip_node->create_subscription<sensor_msgs::msg::Imu>(
    "/livox/imu", rclcpp::SensorDataQoS(),
    [&](const sensor_msgs::msg::Imu::SharedPtr msg) { rx_hip_imu.push_back(*msg); });
  hip_node->ingest_imu_packet(good_imu.data(), good_imu.size());
  hip_node->ingest_point_packet(p1.data(), p1.size());
  hip_node->ingest_point_packet(p2.data(), p2.size());
  rclcpp::spin_some(hip_node);
  ASSERT_EQ(rx_hip_imu.size(), 1U);
  EXPECT_EQ(rx_hip_imu[0].header.frame_id, "mid360s_front_imu");
  ASSERT_EQ(rx_hip_pts.size(), 1U);
  EXPECT_EQ(rx_hip_pts[0].header.frame_id, "mid360s_front_lidar");
  hip_node.reset();

  EXPECT_EQ(target_work_state(false), 0x01U);  // flight default: sampling
  EXPECT_EQ(target_work_state(true), 0x02U);   // bench: idle
  // Must-fail: invalid scan_pattern (9) and dual_emit (2) fail closed without starting SDK2.
  rclcpp::NodeOptions bad_pat_opts;
  bad_pat_opts.parameter_overrides({rclcpp::Parameter("scan_pattern", 1)});
  auto bad_pat = std::make_shared<LivoxDriverNode>(bad_pat_opts);
  EXPECT_TRUE(bad_pat->health_snapshot().config_failed);
  EXPECT_FALSE(bad_pat->health_snapshot().config_ready);
  EXPECT_EQ(
    build_health_msg(bad_pat->health_snapshot(), bad_pat->now()).status[0].level,
    diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  bad_pat.reset();

  rclcpp::NodeOptions bad_dual_opts;
  bad_dual_opts.parameter_overrides({rclcpp::Parameter("dual_emit", 2)});
  auto bad_dual = std::make_shared<LivoxDriverNode>(bad_dual_opts);
  EXPECT_TRUE(bad_dual->health_snapshot().config_failed);
  EXPECT_FALSE(bad_dual->health_snapshot().config_ready);
  EXPECT_EQ(
    build_health_msg(bad_dual->health_snapshot(), bad_dual->now()).status[0].level,
    diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  bad_dual.reset();

  // Must-fail (ESER-001-F10): frozen timestamp overflowing scan_max_points caps memory and
  // reports scan_overflows=1 in /livox/health.
  {
    rclcpp::NodeOptions cap_opts;
    cap_opts.parameter_overrides({rclcpp::Parameter("scan_max_points", 2)});
    auto cap_node = std::make_shared<LivoxDriverNode>(cap_opts);
    for (std::uint16_t c = 0U; c < 3U; ++c) {
      const auto fp = make_pt_pkt(c, kPtpNs);
      cap_node->ingest_point_packet(fp.data(), fp.size());
    }
    const auto cap_h = cap_node->health_snapshot();
    EXPECT_EQ(cap_h.scan_overflows, 1U);
    EXPECT_GT(cap_h.last_pt_steady_ns, 0U);
    const auto ov_pt = make_pt_pkt(3U, kPtpNs);
    cap_node->ingest_point_packet(ov_pt.data(), ov_pt.size());
    EXPECT_EQ(cap_node->health_snapshot().last_pt_steady_ns, cap_h.last_pt_steady_ns);
    const auto back_pt = make_pt_pkt(4U, kPtpNs - 50'000'000ULL);
    cap_node->ingest_point_packet(back_pt.data(), back_pt.size());
    EXPECT_EQ(cap_node->health_snapshot().last_pt_steady_ns, cap_h.last_pt_steady_ns);
    const auto cap_msg = build_health_msg(cap_h, cap_node->now());
    bool found_ov = false;
    for (const auto & kv : cap_msg.status[0].values) {
      if (kv.key == "scan_overflows" && kv.value == "1") {
        found_ov = true;
      }
    }
    EXPECT_TRUE(found_ov);
    cap_node.reset();
  }

  node.reset();
  rclcpp::shutdown();
}

}  // namespace
