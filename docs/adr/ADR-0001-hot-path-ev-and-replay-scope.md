# ADR-0001: EV leaves T1 through a queue; replay scope of Tier-2 packages; EV on FAIL

- Status: Accepted (owner, 2026-12-05, in chat)
- Date: 2026-12-05
- Items: M13 (threads, FAIL), M15 (`t_fail_debounce`), M16 (Tier 2, replay), S21, S24;
  implementation plan section 3

## Context
Review of the implementation plan against rev 126 found three conflicts:
1. The thread ownership table lets T1 publish EV at 50 Hz, but rule 10 forbids ROS calls,
   allocation and mutexes in T1; `rclcpp` publish does both.
2. M16 and S24 require bit-for-bit replay of a 30 s Tier-2 package. The 5 s checkpoint holds
   (x̂, P 27×27, F, L6, s_k) but not the LiDAR map, so T2 cannot re-register scans identically.
3. The severity table says FAIL (GNSS and LiDAR lost, S21) stops EV so PX4 descends. M1–M16 did not
   define EV behaviour on FAIL; only the watchdog (> 100 ms) stopped EV.

## Decision
1. T1 pushes the EV message into an SPSC ring; the ROS I/O thread publishes. Added latency at most
   1 ms; EKF2 compensates through `timestamp_sample`.
2. Tier 1 logs the full `LidarInfoPacket` (Λ, η, T_lin, scan_id, s, Q1–Q5; about 3.4 KB/s).
   T1 replays bit-for-bit from a checkpoint (same binary and architecture); the checkpoint holds the
   OOSM ring and the priors of scans awaiting ACK as well as (x̂, P, F, L6, s_k) (M16). T2 replays bit-for-bit
   only from flight start or from a recorded map snapshot; snapshot size is measured in WP-M0-05.
3. LiDAR, GNSS and optical flow are fused simultaneously (M8, M9); a missing or isolated source is
   dropped and the others continue. FAIL only when all three are lost for `t_fail_debounce` (TREO,
   filters one bad sample only): EV stops, a FAIL event is logged (health, MCAP, Tier-2 dump), and
   PX4 handles the failsafe. odom never stretches EV on IMU integration alone.
   Supersedes the wording of QĐ-13 ("LiDAR and GNSS lost ⇒ FAIL"): with optical flow valid, EV
   continues with its true covariance.

4. EV resumes after FAIL (owner, 2026-12-05): once LiDAR, GNSS or optical flow is valid again for
   `t_fail_debounce`, EV is published again with its true covariance and a FAIL_CLEARED event is
   logged. odom does not change F or the counter; PX4 resets to EV on return and bumps its own
   `xy_reset_counter` (E28). A source counts as available only when T1 fused one of its
   measurements within `t_fail_debounce` (ACKed LiDAR packet, gated GNSS or OF update), not on
   scene quality or sensor validity alone.

## Open
- SITL check: whether PX4 leaves its failsafe mode on its own when EV returns (M4).

## Consequences
- M13 thread text and FAIL predicate, M16 replay scope, S21 split into (a) OF still valid and
  (b) all three lost, S24 wording (T1 replay).
- `params_m15.yaml`: new TREO `t_fail_debounce`.
- Implementation plan severity table: CRITICAL/FAIL applies only to the three-source loss above.
