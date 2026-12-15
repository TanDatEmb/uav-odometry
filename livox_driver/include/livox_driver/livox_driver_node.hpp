// Composable ROS 2 Jazzy node for Livox Mid-360S (SDK2 68ae1e1d, PTP-only, SI units; L0, ICD).
#pragma once
#include <atomic>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>

#include "livox_driver/packet_decoder.hpp"
namespace livox_driver
{
using Cloud2 = sensor_msgs::msg::PointCloud2;
using ImuMsg = sensor_msgs::msg::Imu;
using DiagArr = diagnostic_msgs::msg::DiagnosticArray;
using Lock = std::lock_guard<std::mutex>;
struct DriverHealth
{
  std::string serial;
  std::uint64_t point_packets{0U}, imu_packets{0U}, dropped_non_ptp_pts{0U},
    dropped_non_ptp_imu{0U}, udp_breaks{0U}, accel_unit_faults{0U}, wrong_type_pkts{0U},
    scan_overflows{0U}, last_pt_steady_ns{0U}, last_imu_steady_ns{0U};
  bool ptp_locked{false}, unit_verified{false}, sdk_error{false}, config_ready{true},
    config_failed{false}, multi_device_fault{false};
  SensorStatus sensor;
};
// SDK2 JSON config for one Mid-360S host NIC (same ports as config/mid360s_config.json).
// Empty when `host_ip` is not a dotted IPv4 address.
[[nodiscard]] std::string host_config_json(const std::string & host_ip);
[[nodiscard]] Cloud2 build_pointcloud2_msg(const ScanBatch & batch, const std::string & frame_id);
[[nodiscard]] ImuMsg build_imu_msg(const DecodedImuPacket & pkt, const std::string & frame_id);
[[nodiscard]] DiagArr build_health_msg(
  const DriverHealth & h, const rclcpp::Time & stamp, std::uint64_t now_steady_ns = 0U,
  std::uint64_t stale_ns = kDefaultStaleNs);
class LivoxDriverNode : public rclcpp::Node
{
public:
  explicit LivoxDriverNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions());
  ~LivoxDriverNode() override;
  void ingest_point_packet(const std::uint8_t * data, std::size_t size);
  void ingest_imu_packet(const std::uint8_t * data, std::size_t size);
  [[nodiscard]] DriverHealth health_snapshot() const
  {
    const Lock lk(mtx_);
    DriverHealth h = health_;
    h.config_ready = handshake_.ready();
    h.config_failed = handshake_.failed;
    h.multi_device_fault = registry_.multi_fault;
    return h;
  }

private:
  friend struct SdkBridge;
  std::string lidar_frame_id_{"livox_lidar"}, imu_frame_id_{"livox_imu"};
  double gamma_mps2_{kStdGravityMps2}, accel_band_mps2_{kDefaultAccelBandMps2};
  std::uint64_t stale_ns_{kDefaultStaleNs};
  int scan_pattern_{-1}, dual_emit_{-1};
  bool hold_idle_{false};  // bench only: ask for vendor state 0x02 instead of sampling
  std::uint8_t cmd_mask_{ConfigHandshake::kCoreMask};
  bool sdk_started_{false};
  std::atomic<bool> idle_acked_{false}, shutting_down_{false};
  mutable std::mutex mtx_;
  DeviceRegistry registry_;
  ConfigHandshake handshake_;
  ScanFrameBuilder builder_;
  DriverHealth health_;
  rclcpp::Publisher<Cloud2>::SharedPtr pub_points_;
  rclcpp::Publisher<ImuMsg>::SharedPtr pub_imu_;
  rclcpp::Publisher<DiagArr>::SharedPtr pub_health_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};
}  // namespace livox_driver
