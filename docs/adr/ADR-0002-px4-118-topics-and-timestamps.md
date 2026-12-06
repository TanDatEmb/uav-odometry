# ADR-0002: PX4 1.18 DDS topic names/rates, SensorGps sample time and DDS timesync modes

- Status: Accepted (owner, 2026-12-06, in chat)
- Date: 2026-12-06
- Items: `docs/icd/topics.yaml` (`/fmu/*`), M13 (FC time domain, `sensor_gps`, `UXRCE_DDS_SYNCT`),
  M14 (`EKF2_GPS_CTRL = 2` global-origin prerequisite), ICD appendix (`VehicleOpticalFlow`,
  `DistanceSensor`, `VehicleLocalPosition`)

## Context
Source audit of `TanDatEmb/PX4-Autopilot` @ `uav-odometry/release-1.18`
(`226db56fe426bedc5f6cb598f00506b1a8c65bb4`, WP-M0-02) found six interface facts that differ from
the provisional text in rev 126 and `docs/icd/topics.yaml`:

1. `msg/versioned/VehicleLocalPosition.msg:4` sets `uint32 MESSAGE_VERSION = 1`. In
   `src/modules/uxrce_dds_client/utilities.hpp:35-49` and `dds_topics.h.em:48-61,83,110`,
   `uxrce_dds_client` appends `_v1` to the DDS/ROS 2 topic name. The wire topic is
   `/fmu/out/vehicle_local_position_v1`, not `/fmu/out/vehicle_local_position`. All other eight
   `/fmu/*` topics have `MESSAGE_VERSION = 0` or are unversioned (no suffix).
2. Four required `/fmu/out/*` topics are absent from default
   `src/modules/uxrce_dds_client/dds_topics.yaml`: `vehicle_air_data` (`SENS_BARO_RATE` default
   20 Hz), `vehicle_magnetometer` (`SENS_MAG_RATE` default 15 Hz), `vehicle_optical_flow`
   (`SENS_FLOW_RATE` default 70 Hz), and `distance_sensor` (driver-dependent; `msg/DistanceSensor.msg:3`
   has `timestamp` only, no `timestamp_sample`). `timesync_status` is present with `rate_limit: 10.`
   (`dds_topics.yaml:51-53`), publishes at ~1 Hz once converged (`uxrce_dds_client.cpp:723-726`),
   and shares uORB `PublicationMulti` with MAVLink (`src/lib/timesync/Timesync.hpp:127`).
3. `msg/SensorGps.msg:3-4` has both `timestamp` and `timestamp_sample`. PX4 1.18 migrated
   `EKF2_GPS_DELAY` to `SENS_GPS0_DELAY` / `SENS_GPS1_DELAY` (`param_translation.cpp:202-208`,
   default 110 ms), and `VehicleGPSPosition.cpp:166-171,208-215` already populates
   `timestamp_sample` with `timestamp - delay_us` or hardware PPS. `EKF2.cpp:2648-2652` consumes
   `timestamp_sample` when `timestamp_sample > 0 && timestamp_sample != timestamp` without
   subtracting another GPS delay (`estimator_interface.cpp:185-186`). Subtracting `tau_G` again in
   `odom_core` would double-compensate GNSS delay (same bug class as F3).
4. With default `UXRCE_DDS_SYNCT = 1` (`src/modules/uxrce_dds_client/module.yaml:88-97`),
   `ucdr_serialize_*` (`Tools/msg/templates/ucdr/msg.h.em:138-145`) adds `time_offset = t_Agent - t_PX4`
   to `timestamp` and `timestamp_sample` on `/fmu/out/*`, and `ucdr_deserialize_*` (`msg.h.em:167-169`)
   subtracts `time_offset` on `/fmu/in/*`. In Gazebo SITL, PX4 docs (`docs/en/ros2/user_guide.md:515-525`)
   require `UXRCE_DDS_SYNCT = 0` so Gazebo `/clock` (`use_sim_time: true`) is the single shared
   clock; leaving it enabled would sync simulated time against host wall-clock.
5. `EKF2_GPS_CTRL = 2` (M14: bit 1 = VPOS only) keeps GNSS out of EKF2 xy/vel/yaw, but
   `gnss_height_control.cpp:89-95` requires `_local_origin_lat_lon.isInitialized()`, which
   `gps_control.cpp:187,194,245` only sets from GNSS when bit 0 (`HPOS`) is enabled.
6. `msg/VehicleOpticalFlow.msg:14` names the integration field `integration_timespan_us` (uint32),
   not `integration_timespan`.

## Decision
1. **Wire topics and rates (`docs/icd/topics.yaml`, `px4_config/1.18/dds_topics.yaml`):**
   - Rename `/fmu/out/vehicle_local_position` to `/fmu/out/vehicle_local_position_v1`.
   - Resolve the three `TBD` rates: `/fmu/out/vehicle_optical_flow` = `50` Hz (DDS `rate_limit: 50.`,
     upstream `SENS_FLOW_RATE` 70 Hz), `/fmu/out/distance_sensor` = `50` Hz (DDS `rate_limit: 50.`),
     `/fmu/out/timesync_status` = `1` Hz (converged cadence; DDS `rate_limit: 10.`).
   - Add the four missing publications (`vehicle_air_data` 20 Hz, `vehicle_magnetometer` 15 Hz,
     `vehicle_optical_flow` 50 Hz, `distance_sensor` 50 Hz) in `px4_config/1.18/dds_topics.yaml`.
   - Set `verified: true` on all nine `/fmu/*` rows in `docs/icd/topics.yaml`.
2. **`SensorGps` sample time (M13):** Use `timestamp_sample` with `tau_G = 0` whenever
   `timestamp_sample > 0 && timestamp_sample != timestamp` (matching `EKF2.cpp:2648-2652`). Apply
   fallback `timestamp - tau_G` only if PX4 did not correct `timestamp_sample`.
3. **DDS timestamp synchronisation split (M13, `px4_config/1.18/params.yaml`):**
   - **Hardware (`--profile hardware`):** `UXRCE_DDS_SYNCT = 1`. Outgoing `/fmu/out/*` timestamps
     arrive already shifted to Agent OS UTC (`CLOCK_REALTIME`) and incoming `/fmu/in/*` are shifted
     back to PX4 HRT by `uxrce_dds_client`. `odom_ros` MUST NOT add `estimated_offset` (`theta_hat`)
     a second time; it maps Agent UTC to `CoreTimeNs` (PTP) and monitors `/fmu/out/timesync_status`
     (filtering `source_protocol == SOURCE_PROTOCOL_DDS = 2`) for TSD jumps (`> 5 ms`).
   - **Gazebo SITL (`--profile sitl`):** `UXRCE_DDS_SYNCT = 0`. Both PX4 SITL and ROS 2
     (`use_sim_time: true` via `/clock`) share Gazebo simulation time directly with zero offset.
4. **`EKF2_GPS_CTRL = 2` (M14, owner decision 2026-12-06):** Keep `EKF2_GPS_CTRL = 2` (VPOS only).
   `odom_ros` (M2) shall send `VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN` (`EKF2.cpp:523-529`) once a valid
   global origin is available so EKF2 initializes `_local_origin_lat_lon` and activates `gps_hgt`.
5. **ICD field name fix:** Update `VehicleOpticalFlow` field in M14/ICD appendix from
   `integration_timespan` to `integration_timespan_us`; document `DistanceSensor` as `timestamp`-only.

## Consequences
- `docs/icd/topics.yaml`: 9 `/fmu/*` rows updated (`_v1`, 3 rates resolved, `verified: true`).
- `docs/spec/architecture_rev126.md`: M13, M14, and ICD appendix updated to match decisions 1–5.
- `px4_config/1.18/`: `params.yaml` (`hardware` and `sitl` profiles), `dds_topics.yaml`, and
  `verify_fc_params.py` added with unit and must-fail tests.
- M2 (`odom_ros` / `px4_bridge`): subscribe to `/fmu/out/vehicle_local_position_v1`, filter
  `TimesyncStatus.source_protocol == 2`, avoid double-applying `tau_G` or `theta_hat`, and issue
  `VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN` when global origin is known.
- SITL verification (M0-09 / M2): verify `timesync_status` instance index when MAVLink is active and
  confirm EKF2 activates `gps_hgt` after `VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN`.
