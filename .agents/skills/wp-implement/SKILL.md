---
name: wp-implement
description: Implement one work package (WP-Mx-yy) of uav-odometry end to end, test-first, with evidence.
---

# Implement a work package

1. Read the WP issue: spec references, completion criteria, must-fail case. Read the cited M
   sections in `docs/spec/architecture_rev126.md`, `docs/icd/`, and impacted rows in
   `docs/se/registers.yaml` (`REQ-*`, `BDG-*`, `ASM-*`, `HAZ-*`). For trivial doc/format WPs, record
   "SE impact: none (trivial)".
   Fill the WP issue's design/complexity snapshot (or "not applicable: <reason>"): it is required
   for concurrency, lifecycle, queue, storage-error, near-budget arithmetic or interacting
   deadlines.
2. Check open PRs in this repository and the PX4 fork (AGENTS.md rule 2). Cut
   `<type>/<milestone>-<wp>-<slug>` from the latest `origin/main`.
3. Write the tests first, including the must-fail case. Name math tests by section:
   `TEST(M10FrameTracker, MapClearConservesGlobalCovariance)`. Require independent check/data for
   math, budget, safety and integrity proofs (`docs/se/semp.md`).
   For a WP with a snapshot, add at least one combined scenario that exercises the interacting
   invariants under load or fault (start, stop and restart again; producer and consumer running
   together; backlog; storage loss or partial write; SI versus binary units) and must FAIL on a
   deliberately faulty version. Run it where executable, else name the verification gate that will.
4. Write the smallest code that passes, following `.agents/rules/`. Read thresholds from the
   generated parameter header; never type a number from M15.
5. Update impacted `docs/se/registers.yaml` measurements/statuses (keep unverified assumptions
   `UNVERIFIED`; never self-approve `RISK_ACCEPTED` or `Verified Closed`). For safety or recurring
   defects, record Process RCA + preventive action in the PR.
   If review cycles keep finding new P1 design or interaction defects, apply the complexity
   escalation in `docs/se/semp.md` §3 before the next fix.
6. Run `ci/run_l0.sh` (two sanitizer builds, unit tests, format, tidy, boundary, hot-loop, SE
   registers, ICD/ADR). Run L1 replay if the WP touches the filter or LIO.
7. Write `docs/results/<wp_id>.md`: commands run, numbers, budget impact, and what was not run.
   Say at which commit each number was measured and re-measure after later pushes.
8. Commit with the `commit` skill, push, open the PR with the `pr` skill. State how many new names
   the PR adds and why.
