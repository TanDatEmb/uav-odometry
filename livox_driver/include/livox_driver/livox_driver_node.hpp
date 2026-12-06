// Composable ROS 2 Jazzy node for Livox Mid-360S (SDK2 68ae1e1d, PTP-only, SI units; L0, ICD).
#pragma once
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <mutex>
#include <optional>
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
    dropped_non_ptp_imu{0U}, udp_breaks{0U}, accel_unit_faults{0U};
  bool ptp_locked{false}, unit_verified{false}, sdk_error{false};
};
[[nodiscard]] Cloud2 build_pointcloud2_msg(const ScanBatch & batch, const std::string & frame_id);
[[nodiscard]] ImuMsg build_imu_msg(const DecodedImuPacket & pkt, const std::string & frame_id);
[[nodiscard]] DiagArr build_health_msg(const DriverHealth & health, const rclcpp::Time & stamp);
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
    return health_;
  }

private:
  friend struct SdkBridge;
  std::string primary_serial_;
  double gamma_mps2_{kStdGravityMps2}, accel_band_mps2_{kDefaultAccelBandMps2};
  bool sdk_started_{false};
  mutable std::mutex mtx_;
  std::optional<std::uint32_t> primary_handle_;
  ScanFrameBuilder builder_;
  DriverHealth health_;
  rclcpp::Publisher<Cloud2>::SharedPtr pub_points_;
  rclcpp::Publisher<ImuMsg>::SharedPtr pub_imu_;
  rclcpp::Publisher<DiagArr>::SharedPtr pub_health_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};
}  // namespace livox_driver
