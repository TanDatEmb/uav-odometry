# AGENTS.md

Multi-sensor odometry for PX4 multicopters. `odom_core` is the only fusion point: LiDAR-inertial
odometry (Livox Mid-360S) plus GNSS, magnetometer, barometer, optical flow and range in one ESIKF,
sent to PX4 EKF2 as external vision (EV). Platform: PX4 1.18, ROS 2 Jazzy, Ubuntu 24.04, Orin NX.

## Source of truth (highest first)
1. `docs/se/semp.md` and `docs/se/registers.yaml`: mission/ODD, system requirements (`REQ-*`),
   budgets, assumptions, hazards and review governance (CI-guarded by `check_se_registers.py`).
2. `docs/spec/architecture_rev126.md` sections M1–M16: architectural & mathematical solution.
3. `docs/icd/` (`params_m15.yaml`, `topics.yaml`, `icd_schema.json`): machine-readable copy of M15
   and the ICD. CI checks code against it.
4. `docs/adr/`: accepted design changes to 2 or 3.
5. Code.
Architecture is the solution to requirements; when architecture/code conflicts with requirements,
run impact analysis and escalate to the owner rather than weakening requirements.

## Before changing behaviour
- [CRITICAL] Never invent a threshold. Read it from `docs/icd/params_m15.yaml`. A `TREO` value is
  a development placeholder: results that depend on it are diagnostic, not pass/fail. Changing a
  `DUYET` value, an ICD row or a topic needs an ADR approved by the owner.
- [CRITICAL] No threshold, mode switch or source choice may depend on altitude. LiDAR usefulness
  is decided only by the quality predicates of M11.
- [CRITICAL] Never read or tune on `datasets/manifests/heldout_set.yaml` data. TREO values are
  tuned on `tuning_set.yaml` only.
- [CRITICAL] Never alter requirements or acceptance criteria to get PASS, self-approve
  `RISK_ACCEPTED` hazards, or mark review findings `Verified Closed` without independent evidence
  and owner approval.
- [IMPORTANT] Every significant WP evaluates impacted requirements, assumptions, interfaces,
  budgets and hazards in `docs/se/registers.yaml`; safety or recurring defects include tiered
  Process RCA + preventive check (`.agents/skills/wp-implement/SKILL.md`).
- [IMPORTANT] Every new formula ships with a numeric check or a unit test (finite difference
  error at most 1e-6 for Jacobians) in the same PR.

## Change workflow (hard rules)
1. One work package = one issue = one branch = one PR. Branch: `<type>/<milestone>-<wp>-<slug>`,
   for example `feat/m0-wp03-types-spsc`. Issue title starts with the WP ID (`WP-M0-03`).
   Exception: a WP too large for one PR (500 code lines) may use a parent WP with child PRs. Name
   an integration owner in the parent issue and accept the combined behaviour end to end on the
   final combined head; never split only to meet the line limit. With owner label
   `size:owner-approved` the PR size check warns instead of failing (file and identifier limits
   stay); the PR states why.
2. Before starting run `gh api repos/TanDatEmb/uav-odometry/pulls?state=open` and the same for
   `TanDatEmb/PX4-Autopilot` (fork base branch `uav-odometry/release-1.18`). All sessions share
   one account, so do not filter by author. If a PR is open and this task is not that PR, stop and
   ask the owner.
3. Push the first commit and open the PR (draft is fine) immediately. Label every issue and PR with
   PX4-style `kind:*`, `scope:*`, `milestone:*`, plus `risk:*` / `status:*` / `ci:*` as applicable
   (taxonomy in `.agents/skills/pr/SKILL.md`).
4. Review feedback or CI failure: add commits to the same branch. Never open a replacement PR.
5. [CRITICAL] Never push to `main`, never force-push after review started, never approve a PR.
   Merge only when the owner has said so in chat and the Codex review of the head commit has no
   unresolved findings. Merging is not design approval.
6. Never abandon a PR: finish it, or close it with a comment stating why.
Use the `commit` and `pr` skills.

## Work package steps (skill `wp-implement`)
1. Read the WP issue and the M sections it cites.
2. Write the tests and the must-fail case first (a deliberately wrong input that the test must
   report as FAIL).
3. Write the smallest code that passes, within the limits of `.agents/rules/10-cpp17-rt-safety.md`.
4. Run L0 and L1 locally (`ci/run_l0.sh`), even when GitHub Actions runs them.
5. Put the evidence in `docs/results/<wp_id>.md` (numbers and commands, no bag or MCAP files).

## Working rules
- [CRITICAL] Fix the cause, not the symptom. Write the symptom, the cause and the evidence that
  confirms the cause before a fix. If the cause is not confirmed, say so and do not call it fixed.
- [CRITICAL] Verify before saying done: re-run the check that proves the claim and say what was run
  and what was not. Report build, unit, replay, SITL, HIL and flight evidence as separate claims.
  Never change a threshold to make a test pass.
- [IMPORTANT] Simplest stable design. Never add a mechanism to patch a mechanism you added. Every PR
  states how many new names (types, files, parameters, states) it adds and why.
- [IMPORTANT] Big or unclear task: settle the spec with the owner (short questions with
  consequences) before coding.
- [IMPORTANT] PX4 behaviour claims need evidence: a source path and commit of the fork, or a SITL
  log. Never guess (skill `px4-interface-audit`).
- [IMPORTANT] On the owner's machine keep one working tree per repository: no extra clones or
  worktrees. Heavy builds (PX4, Gazebo) run on CI runners or in the cloud.
- [IMPORTANT] Keep this file under 200 lines. Delete stale rules.

## CI
- L0 (every PR): two builds (TSan; ASan + UBSan), unit tests, clang-format, clang-tidy, boundary,
  real-time hot-loop, SE registers and ICD/ADR checks. L1 (every PR): golden bag replay in lockstep.
  L2 (nightly or label `ci:l2-sitl`): 3 Gazebo smoke scenarios. L3 (before a milestone tag):
  22 seeds on core-sim with zero failures plus 5–10 Gazebo seeds, every must-fail case reports FAIL.
- GitHub Actions may be unavailable (billing). Then a red or missing CI run does not block the
  project: run `ci/run_l0.sh` locally and paste the output in the PR under Verification.

## Repository map
| Path | Content | Rule |
|---|---|---|
| `livox_driver/` | ROS 2 package: SDK2, packet decode, PTP only, PointCloud2 + Imu (m/s²) | never includes `odom_*` |
| `odom_core/` | Pure C++17 filter and LIO (M1–M16) | no ROS, no `px4_msgs` |
| `odom_ros/` | Thin rclcpp wrappers; the only ENU/FLU ↔ NED/FRD conversion | |
| `odom_tools/` | body mask, extrinsic and timesync checks, scoring, log analyzer | each tool has a golden test and a must-fail case |
| `odom_sim/` | Gazebo worlds ENV-A…H, core-sim, fault injector, harness, scenarios S01–S24 | |
| `px4_config/1.18/` | EKF2 parameters, extra DDS topics, FC parameter read-back | |
| `datasets/manifests/` | tuning, held-out and golden bag manifests with SHA256 | data itself never committed |
| `docs/` | spec, icd, adr, test catalog, results | |
| `ci/` | check scripts, local L0 runner, Docker | |
| `.agents/` | rules and skills (`.claude/skills` links here) | single copy |

## Naming
- Classes and files by architectural role (`ScanRegistration`, `FrameTracker`), not by algorithm or
  airframe; algorithm names only for A/B implementations (`EsikfEstimator`).
- New package, public type or top-level directory names are listed in the PR for owner approval.
- Frame, time and unit naming: `.agents/rules/20-px4-frames-and-units.md`.

## Documentation
- Do not create Markdown files unless the task asks for one; update the existing section instead.
- Never commit plans, progress reports or summaries outside `docs/results/`.
