# uav-odometry

Multi-sensor odometry for PX4 multicopters: LiDAR-inertial odometry (Livox Mid-360S) fused with
GNSS, magnetometer, barometer, optical flow and range in one filter on the companion computer,
sent to PX4 EKF2 as external vision.

Platform: PX4 1.18, ROS 2 Jazzy, Ubuntu 24.04, Jetson Orin NX.

Start with `AGENTS.md`. The architecture (M1–M16) is in `docs/spec/`.

## PX4 SITL

The firmware is a submodule pinned to a commit of the fork `TanDatEmb/PX4-Autopilot`, branch
`uav-odometry/release-1.18`. On Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic:

```bash
git submodule update --init --recursive third_party/PX4-Autopilot
bash third_party/PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx   # once, only if PX4 tools are missing
make sitl       # build, 2 jobs (JOBS=n to change)
make sitl-run   # headless x500 in Gazebo
```

A PX4 change goes to the fork first (its own PR), then a PR here moves the submodule pointer. The
fork branch is never rebased or force-pushed, so pinned commits stay reachable.
