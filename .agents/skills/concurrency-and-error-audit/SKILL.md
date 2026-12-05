---
name: concurrency-and-error-audit
description: Audit a uav-odometry change for data races, hot-path violations and error handling before review.
---

# Concurrency and error audit

1. Map every object the change touches to its single writer thread (T_ros_io, T1, T2, watchdog,
   T_log). Two writers is a defect.
2. Check synchronisation: only SPSC rings (`alignas(64)`, release/acquire), SeqLock, plain atomics.
   No mutex, condition variable, `shared_ptr` handoff, allocation, I/O or ROS call in T1 or T2.
3. Check every fallible call returns `[[nodiscard]] ErrorCode` or `Result` and the caller handles
   it with the severity of `.agents/rules/10-cpp17-rt-safety.md`.
4. Run `python3 ci/scripts/check_rt_hotloop.py` and the TSan build; for queues run the 60 s stress
   at 10× rate.
5. Report findings ranked by severity with file:line evidence.
