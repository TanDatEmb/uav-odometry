---
name: wp-implement
description: Implement one work package (WP-Mx-yy) of uav-odometry end to end, test-first, with evidence.
---

# Implement a work package

1. Read the WP issue: spec references, completion criteria, must-fail case. Read the cited M
   sections in `docs/spec/architecture_rev126.md` and the rows of `docs/icd/` they use.
2. Check open PRs in this repository and the PX4 fork (AGENTS.md rule 2). Cut
   `<type>/<milestone>-<wp>-<slug>` from the latest `origin/main`.
3. Write the tests first, including the must-fail case. Name math tests by section:
   `TEST(M10FrameTracker, MapClearConservesGlobalCovariance)`.
4. Write the smallest code that passes, following `.agents/rules/`. Read thresholds from the
   generated parameter header; never type a number from M15.
5. Run `ci/run_l0.sh` (two sanitizer builds, unit tests, format, tidy, boundary, hot-loop, ICD/ADR).
   Run L1 replay if the WP touches the filter or LIO.
6. Write `docs/results/<wp_id>.md`: commands run, numbers, what was not run.
7. Commit with the `commit` skill, push, open the PR with the `pr` skill. State how many new names
   the PR adds and why.
