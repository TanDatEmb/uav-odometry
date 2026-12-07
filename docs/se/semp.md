# Systems Engineering Management Plan (Lean SEMP)

Baseline: Architecture Rev 126 + ESER-001/ESER-002 corrective actions (`docs/se/registers.yaml`).
Execution priority: verify immediately on dev machine, Livox Mid-360S LAN bench, `core-sim`, and Gazebo SITL; gate real-flight checks explicitly at M4/M5 HIL and flight readiness without deferring R&D hazard analysis.

## 1. Baseline Hierarchy & Governance (ESER-002 §6, §14)
1. **Mission & ODD Needs** (`REQ-*` mission/ODD scope, accuracy, integrity, R&D safety)
2. **System & Subsystem Requirements** (`docs/se/registers.yaml`)
3. **Architecture & Interface Baseline** (`docs/spec/architecture_rev126.md` M1–M16, `docs/icd/`)
4. **Accepted Design Decisions** (`docs/adr/ADR-*.md`)
5. **Detailed Design & Code** (`livox_driver/`, `odom_core/`, `odom_ros/`, `px4_config/`, `odom_sim/`)
6. **Verification Evidence** (`docs/results/WP-*.md`, CI L0–L3 logs)

**Hard boundaries:**
- Architecture (M1–M16) is the technical *solution*, not the origin of system requirements. Conflicts between architecture and requirements require explicit impact analysis and owner approval.
- AI Agents must **never**: modify requirements or acceptance criteria to obtain PASS, self-approve `RISK_ACCEPTED`, or mark findings `Verified Closed` without evidence and owner sign-off (enforced by `ci/scripts/check_se_registers.py`).
- Decision authority: only the project owner approves requirements changes, `DUYET`/ICD ADRs, tailoring deferrals, `Verified Closed`, and `Risk Accepted`.

## 2. ESER-002 Gap Analysis & Tailoring (All 13 SE Areas)

| SE Area | Current State & Evidence | Gap Identified | Impact | Tailored Approach & Closure Criterion | Gate |
|---|---|---|---|---|---|
| 1. Stakeholder / CONOPS | Missions N1–N5 & failure expectations in `architecture_rev126.md` §1, §N1–N5 | Not consolidated in requirement hierarchy | High | Consolidated as `REQ-01..REQ-08` in `docs/se/registers.yaml`; no separate CONOPS doc until external users exist | M0 (`#19`) |
| 2. ODD | Environments ENV-A..H and 10 m/s nominal spec | Formal bounds vs test envelopes blurred | High | Explicit nominal/envelope/abort limits in `REQ-01..REQ-02` & `HAZ-01..HAZ-04` | Before M1 (`#14`, `#16`) |
| 3. Requirements Eng. | Math/algorithm criteria strong; system/integrity reqs implicit | No formal req IDs or integrity metrics (AL/PL/TTA) | Crit | Machine-readable `requirements` in `registers.yaml`; integrity contract before M1 (`#16`) | Before M1 (`#16`) |
| 4. Traceability | PRs cite M sections & WPs; `docs/results/` logs checks | No link from WP/PR to REQ/BDG/ASM/HAZ | Med | Required in `wp_task.yml`, `PULL_REQUEST_TEMPLATE.md`, and `registers.yaml` (`traces_to`) | M0 (`#19`) + pilot `WP-M0-05` |
| 5. Technical Budgets | Partial constants in `params_m15.yaml`; static only | No margin/measured tracking (`F01`/`F02`/`F12`) | Crit | Living `budgets` (`BDG-01..07`) with `allowable`/`measured`/margin & PR impact trigger (`#14`) | Before M1 (`#14`, pilot `WP-M0-05`) |
| 6. Technical Risk | F1–F16 failure table in `architecture_rev126.md` | Missing common-cause, residual risk, owners (`R01–R15`) | High | Active `risks_and_hazards` register (`RSK-*`, `HAZ-*`) updated on WP/review events | M0 (`#19`) -> M5 |
| 7. System Safety | QĐ-18/S16 EV cutoff check; F07/F08 deferred in `#17` | R&D flight hazards lacked pre-flight bounds (`F07`/`F08`) | Crit | R&D Hazard Analysis (`HAZ-01..04`) tracked before M1/M2 & flight tests; no commercial redundancy claim (`#17`) | Before M1/SITL & pre-flight |
| 8. Assumption Mgmt | Key assumptions embedded in M13/M14/M15 prose | No owner, due gate, or invalidation impact | High | `assumptions` (`ASM-01..07`) strictly `UNVERIFIED` until proven (`check_se_registers.py`) | M0 (`#19`) -> M5 |
| 9. Trade Study / ADR | `ADR-0001..0003` + choice table D-a..D-e | Decisions scattered between spec and ADRs | Low | Keep `docs/adr/` for breaking/architectural trades; index rationale in ADRs (`ADR-0000` template) | Ongoing |
| 10. Technical Perf. Measures | L0–L3 test catalog + `PerfCounter` (`WP-M0-03`) | No milestone TPM tracking beyond WP count | Med | Track localization error, p99 latency, RAM, and drop counts in `BDG-*` measured fields per milestone | M1–M5 gates |
| 11. Independent V&V | Must-fail tests, Rule Bot, Codex PR review | Same math model shared across spec/code/test (`R11`) | High | Require independent check (Evo/RTK GT, Gazebo ground truth, finite-diff, hardware capture); Codex + owner separate from author | Every PR; gates M1–M5 |
| 12. Lifecycle Eng. | `verify_fc_params.py` (`#11`), `ptp4l` configs, MCAP Tier-1/2 | Commissioning, rollback, field config drift partial | Med | Commissioning checklists in `px4_config/` & `livox_driver/`; full maintenance SOP deferred to M5 pre-flight (no field fleet yet) | M5 pre-flight |
| 13. Continuous Review | L0–L3 test cadence & ESER-001/002 external reviews | Triggered ad-hoc; findings not tracked with CAPA | High | 4-layer cadence in `implementation_plan.md` + `review_findings` CI-guarded lifecycle in `registers.yaml` | M0 (`#19`) ongoing |

## 3. Operating Loops
- **Budget Management (§7):** Every significant PR touching algorithm, rate, speed limit, hardware, or ICD must inspect impacted `BDG-*` items. For `DUYET` budgets, `measured > allowable` forces `status: EXCEEDED` and an event-driven review before merging (`check_se_registers.py` blocks fake `PASS`). `TREO` budgets remain diagnostic (`TRACKED`/`DIAGNOSTIC` only, never formal `PASS` or mandatory merge exceedance), and `TARGET_TBD` budgets keep `allowable: null` until approved in `params_m15.yaml` / ADR.
- **Tiered RCA / CAPA (§10):** Safety-critical bugs, recurring defects, or review escapes require documenting **Technical Cause**, **Process Root Cause**, **Preventive Action** (template/CI guard/skill rule), and **Effectiveness Check** in the PR and `docs/results/`. Trivial hygiene edits use proportional lightweight checks.
- **Complexity escalation (§10a):** When consecutive review cycles on one WP find new P1 design or interaction defects, a fix breaks another invariant, an accepted configuration violates a budget, or a test or CI reports PASS while a reproduced requirement failure exists, stop local patching and run a short design reassessment limited to the affected subsystem (no project-wide freeze). Record the newly found assumption, behaviour and interaction matrix, the revised combined-scenario tests and the owner decision before the next fix. For a single safety-critical event use judgment; do not wait for a second finding. Report the trigger to the owner so an early review can be opened.
- **Assumption Discipline (§11):** Approved architectural assumptions remain `UNVERIFIED` until hardware, SITL, or mathematical evidence closes them.
- **Review Finding Closure (§13):** Lifecycle: `Acknowledged` -> `Accepted` -> `Planned` -> `Implemented` -> (`Verified Closed` | `Risk Accepted`). Only the owner moves items to terminal states with recorded evidence (`check_se_registers.py`).
