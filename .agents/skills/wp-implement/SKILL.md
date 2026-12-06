---
name: wp-implement
description: Implement one work package (WP-Mx-yy) of uav-odometry end to end, test-first, with evidence.
---

# Implement a work package

1. Read the WP issue: spec references, completion criteria, must-fail case. Read the cited M
   sections in `docs/spec/architecture_rev126.md`, `docs/icd/`, and impacted rows in
   `docs/se/registers.yaml` (`REQ-*`, `BDG-*`, `ASM-*`, `HAZ-*`). For trivial doc/format WPs, record
   "SE impact: none (trivial)".
2. Check open PRs in this repository and the PX4 fork (AGENTS.md rule 2). Cut
   `<type>/<milestone>-<wp>-<slug>` from the latest `origin/main`.
3. Write the tests first, including the must-fail case. Name math tests by section:
   `TEST(M10FrameTracker, MapClearConservesGlobalCovariance)`. Require independent check/data for
   math, budget, safety and integrity proofs (`docs/se/semp.md`).
4. Write the smallest code that passes, following `.agents/rules/`. Read thresholds from the
   generated parameter header; never type a number from M15.
5. Update impacted `docs/se/registers.yaml` measurements/statuses (keep unverified assumptions
   `UNVERIFIED`; never self-approve `RISK_ACCEPTED` or `Verified Closed`). For safety or recurring
   defects, record Process RCA + preventive action in the PR.
6. Run `ci/run_l0.sh` (two sanitizer builds, unit tests, format, tidy, boundary, hot-loop, SE
   registers, ICD/ADR). Run L1 replay if the WP touches the filter or LIO.
7. Write `docs/results/<wp_id>.md`: commands run, numbers, budget impact, and what was not run.
8. Commit with the `commit` skill, push, open the PR with the `pr` skill. State how many new names
   the PR adds and why.
