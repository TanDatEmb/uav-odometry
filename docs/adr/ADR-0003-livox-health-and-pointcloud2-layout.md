# ADR-0003: `/livox/health` message type and `/livox/points` `PointCloud2` binary layout

- Status: Accepted (owner approved in chat 2026-12-06)
- Date: 2026-12-06
- Items: `docs/icd/topics.yaml` (`/livox/health`, `/livox/points`), `docs/icd/params_m15.yaml` (`livox_stale_timeout`, `livox_scan_max_points`), L0 (`livox_driver`), ICD §623

## Context
1. `docs/icd/topics.yaml` left `/livox/health` as `msg_type: TBD` with `todo: WP-M0-04` and
   `time_domain: core`, `rate_hz: 1`, `qos: reliable`. `livox_driver` must not depend on `odom_*`
   packages (AGENTS.md repository map).
2. `docs/icd/topics.yaml` defines 10 `/livox/points` `PointCloud2` fields:
   `x y z range azimuth elevation t_ns reflectivity tag flags (no-return kept)`. ROS 2
   `sensor_msgs/msg/PointField` has no `UINT64`/`INT64` datatype; storing a 19-digit Unix PTP
   nanosecond epoch (`~1.795e18`) in IEEE 754 `FLOAT64` (53-bit significand) truncates ~256 ns of
   sub-scan timing resolution.

## Decision
1. **`/livox/health` message type:** Use standard ROS 2 `diagnostic_msgs/msg/DiagnosticArray` at
   1 Hz (`reliable` QoS). Its `header.stamp` carries the `core` timestamp, and its single
   `DiagnosticStatus` entry (`name: "livox_driver"`, `hardware_id: <serial>`) reports `OK`/`WARN`/
   `ERROR` plus key-value counters (`ptp_locked`, `point_packets`, `imu_packets`, `udp_breaks`,
   `dropped_non_ptp`, `accel_unit_faults`). No custom message package is added.
2. **`/livox/points` `PointCloud2` layout (32 bytes/point, little-endian):**
   - `x`, `y`, `z`, `range`, `azimuth`, `elevation`: `FLOAT32` at offsets `0, 4, 8, 12, 16, 20`
     (metres and FLU radians; spherical depth-0 no-returns keep `azimuth`/`elevation` with
     `range = 0.0` and `x = y = z = 0.0`).
   - `t_ns`: `UINT32` at offset `24`, storing the exact 1 ns offset from `header.stamp` (which holds
     the scan-start PTP timestamp in `sec` + `nanosec`). Covers > 4.29 s per scan without `FLOAT64`
     truncation.
   - `reflectivity`, `tag`, `flags`: `UINT8` at offsets `28, 29, 30` (1 pad byte at `31`).
     `flags` bitmask: bit 0 (`0x01`) = `no_return`, bit 1 (`0x02`) = `udp_gap`, bit 2 (`0x04`) =
     `invalid_angle`.
3. **Livox-SDK2 pin:** Embed `Livox-SDK2` commit `68ae1e1dc77f61f03c95d7c2809831e198d0aedd` as a
   git submodule at `livox_driver/third_party/livox_sdk2` and hide its bundled `spdlog 1.3.1`
   symbols via `-Wl,--exclude-libs,liblivox_lidar_sdk_static.a`.
4. **Driver health and scan-buffer thresholds (`docs/icd/params_m15.yaml`):**
   - `livox_stale_timeout` (`0.5 s`, `TREO`): `/livox/health` transitions to `WARN ("stale")` when
     `steady_clock` elapsed time since the last accepted PTP point or IMU packet exceeds this value.
   - `livox_scan_max_points` (`50000` points, `DUYET`): hard per-scan point cap in
     `ScanFrameBuilder` (`ESER-001-F10`; bounds Mid-360S 200k/400k pts/s × 0.1 s with margin);
     excess points arriving before timestamps advance are dropped, flagged (`udp_gap`), and counted
     in `scan_overflows`.
   - `livox_driver` generates `livox_driver/params_generated.hpp` directly from
     `docs/icd/params_m15.yaml` via `ci/scripts/gen_params.py --namespace livox_driver::params` (no
     `odom_core` dependency), and `livox_driver.launch.py` leaves threshold overrides empty by
     default so node defaults originate solely from `params_generated.hpp`.

## Consequences
- `docs/icd/topics.yaml`: `/livox/health` resolved from `TBD` to
  `diagnostic_msgs/msg/DiagnosticArray` (`todo: WP-M0-04` removed).
- `odom_ros` (M2) decodes `/livox/points` point timestamps as
  `header.stamp_ns + static_cast<uint64_t>(t_ns)` with exact 1 ns resolution and checks
  `flags & 0x01` (no-return) and `flags & 0x02` (UDP gap).
- `odom_ros` / arming checks can inspect `/livox/health` directly via standard `diagnostic_msgs`.
