# ADR-0005: M1 ESIKF math and T1/T2 interface decisions

- Status: Accepted (owner, project thread 2026-12-14, with decision 4 as written here)
- Date: 2026-12-14
- Items: M2, M3, M4, M8, M13, M15, ICD rows `ImuSample` and `LidarInfoPacket`

## Context
A pre-code review of the M1 filter design found gaps in rev126 (project thread, issue WP-M1-01).
Checks: `ci/scripts/tests/test_spec_numeric_m2_m3.py`.

1. `Phi = I + F dt` differs from the Jacobian of the M3 recursion by more than the 1e-6 limit of
   AGENTS.md (about 3e-4 at 5 rad/s, 5 ms).
   A per-sample noise model also makes `P` depend on where an interval is split (25 % in position).
2. The first-order reset differs by about 8e-4 for a 0.07 rad correction.
3. L7 had no initial covariance; a block-diagonal one drops the attitude / accelerometer-bias term.
4. `dt <= 20 ms` as a reject rule locks the filter out after one gap if the reference time is kept,
   and skipping the gap leaves the state behind (1 m at 10 m/s over 100 ms).
5. No rule for the pose at scan end when the last IMU sample is earlier than `t_e`.
6. The STALE gate of M8 runs in T1 and needs the median inlier range, which the packet lacks.
7. 200 state entries span 0.995 s, less than `T_rep`. One shared 520 B slot per measurement does
   not fit 740 000 B: 128 slots are fewer than the about 155 measurements per second of
   `docs/icd/topics.yaml`.
8. A SPSC producer cannot drop the oldest scan.

## Decision
The text added to M2, M3, M4, M8, M13, M15 and the ICD table in this change. In short:
1. Discrete `Phi_d`; process noise from the continuous densities
   (`Q_d = N dt + (F N + N F^T) dt^2/2 + F N F^T dt^3/3`, `N = G Q_c G^T`); reset `G = blockdiag(J_r(dtheta), I)`.
2. L7 covariance with the `theta`-`b_a` cross term.
3. IMU gap over 20 ms: sub-steps of at most 5 ms with inflated noise; over 100 ms EV resumes only
   after an accepted LiDAR or GNSS position update.
4. Saturation: bias rows of K zeroed (Joseph form) until the first accepted LiDAR packet whose
   `t_end` is at or after the last saturated sample. GNSS does not release the mask before that
   scan; only while L6 is BLIND does an accepted GNSS position update at or after the last
   saturated sample release it.
5. Pose at `t_e`: wait for the next IMU sample; after 15 ms drop the scan and count it.
6. `LidarInfoPacket.median_range_m`.
7. Replay rings split by type, 201 state entries, at most 740 000 B.
8. Scan queue: producer drops the newest, consumer keeps the latest.
9. New TREO rows with `value: null`: `sigma_range`, `theta_vib`, `knn_max_dist`,
   `imu_gap_noise_scale`, `o6_noise_scale`. No value is chosen here.

## Open (owner)
- Values of the null rows above and of `s_vox`, `scan_points_target`, `k_boot`, `n_prom`: M1 code
  that needs one cannot run until it is set.
- `kMaxScanPoints` is 24 000 in `icd_structs.hpp` while `livox_scan_max_points` allows 50 000
  (dual return is about 40 000 points per scan).
- The saturation mask leaves the cross-covariance in place after it ends.

## Consequences
- C++ follows in later M1 work packages: `LidarInfoPacket` (+8 B), checkpoint state of 29 nominal
  values instead of 27, replay ring layout.
- The work package that implements decision 4 tests the release rule, with a must-fail case where a
  GNSS update before the covering scan, outside BLIND, releases the mask.
- FAIL entry and exit are not decided here (issue #13).
