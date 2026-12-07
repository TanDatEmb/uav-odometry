---
name: pr
description: Create or update a pull request for uav-odometry with truthful verification evidence.
---

# Pull request

The PR title becomes the squash commit on `main`, so it uses the commit format.

Before creating:
- No other open PR in this repository or the PX4 fork that this task is not (AGENTS.md rule 2).
- The branch was cut from the latest `origin/main`.

Body follows `.github/PULL_REQUEST_TEMPLATE.md`: WP ID, problem, change and new names, spec
references, verification (exact commands and real results; what was NOT run), must-fail result,
risk.

Open the PR (draft is fine) after the first push, through the REST API if `gh pr create` is
unavailable:
`gh api repos/TanDatEmb/uav-odometry/pulls -f title=... -f head=<branch> -f base=main -f body=...`.

Fix review or CI feedback with new commits on the same branch. Never approve a PR. Merge only when
the owner has said so in chat and the Codex review of the head commit has no unresolved findings.

## Labels (PX4-style taxonomy)

Apply labels to every issue and PR at creation, and update `status:*` on transitions:
- `kind:*` (1 required): `kind:feature`, `kind:bug`, `kind:improvement`, `kind:refactor`, `kind:docs`, `kind:test`, `kind:chore`, `kind:adr`.
- `scope:*` (1+ required): `scope:odom-core`, `scope:livox-driver`, `scope:odom-ros`, `scope:odom-tools`, `scope:odom-sim`, `scope:px4-config`, `scope:icd-adr`, `scope:ci-infra`, `scope:docs`.
- `milestone:*` (1 required on WP work): `milestone:m0` … `milestone:m5`.
- `risk:*` (when applicable): `risk:safety-critical` (arming, failsafe, estimation/EV, time/unit/frame invariants), `risk:breaking-change` (ICD, topic, DUYET param, public API), `risk:performance` (RT hot-loop, latency, memory).
- `status:*` (lifecycle): `status:needs-adr-approval` (draft waiting on owner `duyệt`), `status:needs-review` (ready for Codex/owner review), `status:needs-author-action` (fixing review findings), `status:needs-testing` (pending bench/SITL/HIL/flight), `status:blocked`. Remove transient `status:*` labels when merged/closed.
- `size:owner-approved`: set only by the owner; PR size (500 code lines) becomes a warning in the rule bot. The PR states why.
- `ci:*`: `ci:l2-sitl` (run L2 Gazebo smoke scenarios on PR).
