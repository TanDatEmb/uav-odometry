---
name: icd-and-param-guard
description: Change or add a threshold, ICD row, topic or MCAP channel in uav-odometry without breaking the single source of truth.
---

# ICD and parameter guard

1. Find the item in `docs/icd/params_m15.yaml` or `docs/icd/topics.yaml`. Note its status
   (`DUYET` or `TREO`).
2. A `DUYET` value, an ICD row, a topic or a frame convention changes only with an ADR:
   copy `docs/adr/ADR-0000-template.md`, fill derivation, data source and consequence, status
   Proposed. The owner sets Accepted.
3. Edit the YAML, then the spec section it mirrors, in the same PR.
4. Run `python3 ci/scripts/gen_params.py` (when present) and `python3 ci/scripts/check_icd_and_adr.py`.
5. If the change affects logging, update the Boot Header fields (M16) in the same PR.
