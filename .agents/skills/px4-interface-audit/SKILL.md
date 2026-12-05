---
name: px4-interface-audit
description: Check a claim about PX4 1.18 behaviour, a uORB/DDS field or an EKF2 parameter by reading the fork source, before code depends on it.
---

# PX4 interface audit

1. Use the fork `TanDatEmb/PX4-Autopilot`, branch `uav-odometry/release-1.18`. Record the commit.
2. Read the source; never answer from memory. Typical places: `msg/` (fields), 
   `src/modules/ekf2/` (EV, height, reset logic), `src/modules/uxrce_dds_client/dds_topics.yaml`,
   `src/modules/commander/HealthAndArmingChecks/`.
3. Write the finding as path:line plus commit in the PR or `docs/results/`.
4. If behaviour matters at runtime (resets, failsafe, timestamps), confirm it in SITL and cite the
   log.
5. Update `px4_config/1.18/params.yaml` and `verify_fc_params.py` when parameters are involved.
