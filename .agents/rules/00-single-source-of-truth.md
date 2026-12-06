# 00 — Single source of truth

- [CRITICAL] System requirements, ODD, budgets, assumptions and hazards live in `docs/se/semp.md`
  and `docs/se/registers.yaml` (guarded by `ci/scripts/check_se_registers.py`). Architecture M1–M16
  is the solution, not the origin of requirements; never alter a requirement or acceptance criterion
  to make an implementation pass.
- [CRITICAL] Definitions, conditions and thresholds come only from M1–M16 of
  `docs/spec/architecture_rev126.md` and their machine copy in `docs/icd/`. Never restate a number in
  code, comments or docs: reference the parameter name (generated into `params_generated.hpp`).
- [CRITICAL] Changing a `DUYET` threshold, an ICD row, a topic or a frame convention requires
  `docs/adr/ADR-NNNN-<slug>.md` with status Accepted by the owner. `ci/scripts/check_icd_and_adr.py`
  blocks the PR otherwise. Old ADRs are never deleted; a later ADR supersedes them.
- [CRITICAL] No altitude threshold anywhere (owner rule N1/N2): LiDAR, GNSS and mode logic use the
  data quality predicates of M9 and M11 only.
- [CRITICAL] Tuning uses `datasets/manifests/tuning_set.yaml` only. Never open, replay or compute
  statistics on `heldout_set.yaml` data except in the final evaluation step of a milestone gate.
- [IMPORTANT] A `TREO` value moves to `DUYET` only with a derivation, its data source and the
  milestone, recorded in `params_m15.yaml` and an ADR.
- [IMPORTANT] Do not design for companion computer death (QĐ-18): only check PX4's own failsafe.
- [IMPORTANT] One working tree per repository on the owner's machine; no extra clones or worktrees.
