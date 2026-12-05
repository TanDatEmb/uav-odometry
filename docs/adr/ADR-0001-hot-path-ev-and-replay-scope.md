# ADR-0001: EV leaves T1 through a queue; replay scope of Tier-2 packages; EV on FAIL

- Status: Proposed
- Date: 2026-12-05
- Items: M13 (threads), M16 (Tier 2, replay), S24, S21; implementation plan section 3

## Context
Review of the implementation plan against rev 126 found three conflicts:
1. The thread ownership table lets T1 publish EV at 50 Hz, but rule 10 forbids ROS calls,
   allocation and mutexes in T1; `rclcpp` publish does both.
2. M16 and S24 require bit-for-bit replay of a 30 s Tier-2 package. The 5 s checkpoint holds
   (x̂, P 27×27, F, L6, s_k) but not the LiDAR map, so T2 cannot re-register scans identically.
3. The severity table says FAIL (GNSS and LiDAR lost, S21) stops EV so PX4 descends. M1–M16 do not
   define EV behaviour on FAIL; only the watchdog (> 100 ms) stops EV.

## Decision (proposed)
1. T1 pushes the EV message into an SPSC ring; the ROS I/O thread publishes. Added latency at most
   1 ms; EKF2 compensates through `timestamp_sample`.
2. Tier 1 logs the full `LidarInfoPacket` (Λ, η, T_lin, scan_id, s, Q1–Q5; about 3.4 KB/s).
   T1 replays bit-for-bit from a checkpoint (same binary and architecture). T2 replays bit-for-bit
   only from flight start or from a recorded map snapshot; map snapshot size is measured in
   WP-M0-05 before deciding. S24 and M16 wording change accordingly.
3. Open, owner decision: on FAIL either stop EV (PX4 failsafe) or keep EV with covariance inflated
   by the IMU/OF drift model.

## Consequences
M13 thread table, M16 replay text, S24 criterion, `LidarInfoPacket` MCAP channel, and the severity
table of the implementation plan.
