---
name: commit
description: Write a traceable Conventional Commit for uav-odometry when the user asks to commit.
---

# Commit

Format: `type(scope): imperative summary [WP-Mx-yy]`

- `type`: feat | fix | docs | refactor | perf | test | build | ci | chore | revert
- `scope`: package (`odom_core`, `livox_driver`, `odom_ros`, `odom_tools`, `odom_sim`) or `px4`,
  `docs`, `ci`, `agents`.
- Summary: lowercase, imperative, at most 72 characters including the WP tag.
- One commit = one logical change.

Body (wrap at 72):
- Explain why, not what.
- Behaviour changes add `Refs: Mxx` and either `Tests: <command that was run>` or
  `NOT RUN: <reason>`.

Trailer: `Assisted-by: <tool>:<model-id>`. Never name AI in `Co-Authored-By` or `Signed-off-by`.

Never commit to `main`. Check `git status` and stage files explicitly.
