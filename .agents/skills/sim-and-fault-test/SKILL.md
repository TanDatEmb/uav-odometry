---
name: sim-and-fault-test
description: Build or run uav-odometry test scenarios (S01–S24) on core-sim and Gazebo, with fault injection and must-fail checks.
---

# Simulation and fault tests

1. Verify the tool before using it (spec section "Kiểm chứng công cụ test"): golden test passed,
   pre-run report, must-fail result. A result without these three is not valid.
2. Harness pre-checks: one process lock, no stale PX4, PX4 commit printed, all parameters read back,
   seed recorded, heartbeat of every stream.
3. Scenarios live in `odom_sim/scenarios/Sxx.yaml` with a `must_fail/` twin.
4. Run count: 22 seeds on core-sim with zero failures (detects a 10 % failure rate with 90 %
   confidence), then 5–10 Gazebo seeds for comparison. Five seeds give a max, not a p95.
5. Every must-fail run must report FAIL; if it passes, the test itself is wrong.
6. Results go to `docs/results/` as numbers; logs stay out of git.
