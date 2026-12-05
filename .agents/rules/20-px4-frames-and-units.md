# 20 — PX4, frames, time and units

## Time
- Absolute time is `int64_t` nanoseconds in strong types: `PtpTimeNs` (Livox), `Px4TimeNs` (only in
  `odom_ros` before adding the timesync offset), `CoreTimeNs` (the only domain inside `odom_core`),
  `DurationNs`. Subtracting two different domains must not compile.
- Three names: `t_sample_ns` (when the sensor measured; the only time used by the filter and OOSM),
  `t_rx_ns` (log and jitter only), `t_pub_ns` (watchdog and latency only).

## Frames
- Transforms read right to left: `T_o_from_i * p_in_i` gives `p_in_o`. Vectors:
  `<quantity>_<point>_in_<frame>_<unit>`, for example `p_i_in_o_m`, `v_i_in_o_mps`.
- Frame tags: `FrameL`, `FrameI`, `FrameB` (FRD), `FrameS`, `FrameO`, `FrameE` (ENU), `FrameF`.
  `FrameNed` exists only in `odom_ros/frame_adapter.hpp`, the single ENU/FLU ↔ NED/FRD conversion.

## Values
- SI suffixes on every quantity: `_m`, `_rad`, `_mps`, `_radps`, `_mps2`, `_s`, `_ms`, `_us`, `_ns`,
  `_hz`, `_pct`. Raw units only at the boundary: `_g`, `_deg`, `_cdeg`.
- Livox acceleration is converted from g to m/s² exactly once, in `livox_driver`. Boundary check at
  rest: the norm is within the band of `params_m15.yaml`.
- Angles are `AngleRad`; differences only through `angle_diff(a, b)` (wrap to (−π, π]).
- No magic values for missing data: `std::optional<T>` or a validity flag with a positive, finite
  variance.

## PX4 1.18
- Reference source: fork `TanDatEmb/PX4-Autopilot`, branch `uav-odometry/release-1.18`. Cite path
  and commit for every claim about PX4 behaviour.
- EKF2 parameters come from `px4_config/1.18/params.yaml` (EV as the only horizontal source, height
  reference baro). `EKF2_EV_DELAY = 0` because EV carries `timestamp_sample`.
- Frame changes follow PX4: a step with `reset_counter` + 1, never a sliding frame.

## Topics
- Every topic is declared in `docs/icd/topics.yaml` with seven fields: `name`, `msg_type`,
  `rate_hz`, `qos`, `frame_id`, `time_domain`, `owner_node`. CI compares code and file.
