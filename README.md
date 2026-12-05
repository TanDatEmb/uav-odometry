# uav-odometry

Multi-sensor odometry for PX4 multicopters: LiDAR-inertial odometry (Livox Mid-360S) fused with
GNSS, magnetometer, barometer, optical flow and range in one filter on the companion computer,
sent to PX4 EKF2 as external vision.

Platform: PX4 1.18, ROS 2 Jazzy, Ubuntu 24.04, Jetson Orin NX.

Start with `AGENTS.md`. The architecture (M1–M16) is in `docs/spec/`.
