"""Portable launch file for livox_driver (Mid-360S only; no hardcoded host IP, NIC, or serial)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ALWAYS = [
    ("config_path", "", str, "Optional Livox-SDK2 JSON config path (overrides host_ip)."),
    ("host_ip", "", str, "Host NIC IPv4 for zero-JSON Mid-360S auto-discovery."),
    ("primary_serial", "", str, "Optional Mid-360S serial (required if 2+ lidars share LAN)."),
    ("lidar_frame_id", "livox_lidar", str, "PointCloud2 header.frame_id."),
    ("imu_frame_id", "livox_imu", str, "Imu header.frame_id."),
    ("scan_period_ms", "100.0", float, "Scan batch period in ms (0 < period <= 4294.0)."),
    ("gamma_mps2", "9.80665", float, "Local gravity magnitude in m/s^2."),
    ("verify_unit_on_startup", "true", bool, "Enforce startup accel unit check once."),
    ("scan_pattern", "-1", int, "-1=sensor default, 0=non-repetitive (the only mode the vendor supports)."),
    ("dual_emit", "-1", int, "-1=sensor default, 0=single return, 1=dual return."),
]
OPTIONAL = [
    ("stale_timeout_ms", float, "Optional health stale timeout override in ms (default from M15)."),
    ("accel_unit_band_mps2", float, "Optional startup accel unit band override in m/s^2 (M15)."),
    ("scan_max_points", int, "Optional max points per scan override (default from M15)."),
]


def _make_node(context):
    cast = {bool: lambda s: s.lower() in ("1", "true", "yes"), float: float, int: int, str: str}
    params = {n: cast[t](LaunchConfiguration(n).perform(context)) for n, _, t, _ in ALWAYS}
    for n, t, _ in OPTIONAL:
        raw = LaunchConfiguration(n).perform(context).strip()
        if raw:
            params[n] = cast[t](raw)
    return [Node(package="livox_driver", executable="livox_driver_node",
                 name="livox_driver", output="screen", parameters=[params])]


def generate_launch_description() -> LaunchDescription:
    args = [DeclareLaunchArgument(n, default_value=d, description=desc) for n, d, _, desc in ALWAYS]
    args += [DeclareLaunchArgument(n, default_value="", description=desc) for n, _, desc in OPTIONAL]
    return LaunchDescription(args + [OpaqueFunction(function=_make_node)])
