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

  // Valid stationary PTP IMU (1g -> 9.80665 m/s^2) publishes normally.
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
  EXPECT_EQ(node->health_snapshot().accel_unit_faults, 0U);

  // Must-fail: non-PTP IMU packet is dropped and clears ptp_locked!
  auto bad_ptp = good_imu;
  bad_ptp[11U] = 0U;
  node->ingest_imu_packet(bad_ptp.data(), bad_ptp.size());
  rclcpp::spin_some(node);
  EXPECT_EQ(rx_imu.size(), 1U);
  EXPECT_EQ(node->health_snapshot().dropped_non_ptp_imu, 1U);
  EXPECT_FALSE(node->health_snapshot().ptp_locked);

  // Must-fail: raw-g scale fault (0.102g -> 1.0 m/s^2 at rest) trips accel_unit_fault and blocks!
  auto bad_g = good_imu;
  const float unscaled_g = 0.102F;
  std::memcpy(bad_g.data() + 36U + 20U, &unscaled_g, sizeof(unscaled_g));
  node->ingest_imu_packet(bad_g.data(), bad_g.size());
  rclcpp::spin_some(node);
  EXPECT_EQ(rx_imu.size(), 1U);
  EXPECT_EQ(node->health_snapshot().accel_unit_faults, 1U);
  EXPECT_EQ(node->health_snapshot().dropped_non_ptp_imu, 1U);
  EXPECT_EQ(
    build_health_msg(node->health_snapshot(), node->now()).status[0].level,
    diagnostic_msgs::msg::DiagnosticStatus::ERROR);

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

  node.reset();
  rclcpp::shutdown();
}

}  // namespace
