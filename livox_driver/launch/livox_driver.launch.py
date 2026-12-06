"""Portable launch file for livox_driver (Mid-360S only; no hardcoded host IP, NIC, or serial)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    spec = [
        ("config_path", "", str, "Optional Livox-SDK2 JSON config path (overrides host_ip)."),
        ("host_ip", "", str, "Host NIC IPv4 for zero-JSON Mid-360S auto-discovery."),
        ("primary_serial", "", str, "Optional Mid-360S serial (required if 2+ lidars share LAN)."),
        ("lidar_frame_id", "livox_lidar", str, "PointCloud2 header.frame_id."),
        ("imu_frame_id", "livox_imu", str, "Imu header.frame_id."),
        ("scan_period_ms", "100.0", float, "Scan batch period in ms (0 < period <= 4294.0)."),
        ("stale_timeout_ms", "500.0", float, "Health stale timeout in ms."),
        ("gamma_mps2", "9.80665", float, "Local gravity magnitude in m/s^2."),
        ("accel_unit_band_mps2", "1.0", float, "Startup stationary gravity band in m/s^2 (DUYET)."),
        ("verify_unit_on_startup", "true", bool, "Enforce startup accel unit check once."),
        ("scan_pattern", "-1", int, "-1=sensor default, 0=non-rep, 1=rep, 2=low-fps."),
        ("dual_emit", "-1", int, "-1=sensor default, 0=single return, 1=dual return."),
    ]
    args = [DeclareLaunchArgument(n, default_value=d, description=desc) for n, d, _, desc in spec]
    params = [{n: ParameterValue(LaunchConfiguration(n), value_type=t) for n, _, t, _ in spec}]
    return LaunchDescription(args + [
        Node(package="livox_driver", executable="livox_driver_node",
             name="livox_driver", output="screen", parameters=params),
    ])
