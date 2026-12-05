---
name: mcap-incident-triage
description: Analyse a uav-odometry flight log or Tier-2 incident package (MCAP) and turn the finding into a regression test before fixing.
---

# MCAP incident triage

1. Run `odom_tools/log_analyzer` on the file. Reject it if the Boot Header is missing or invalid.
2. Check build identity: commit, dirty flag, compiler flags, CPU architecture, config hashes.
3. Read health bitmask, mode changes, NIS, s, ρ_k, o_ptp and the timesync offset around the trigger.
4. Replay: T1 replays bit-for-bit from the nearest checkpoint only with the same binary and
   architecture; otherwise compare within the replay tolerance. Do not claim bit-for-bit T2 replay
   unless the map state was recorded.
5. Write the cause with evidence, then a regression test that fails before the fix.
