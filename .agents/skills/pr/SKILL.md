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
