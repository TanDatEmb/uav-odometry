# ADR-0007: filter the airframe with a radius cut; noise filtering stays separate

- Status: Accepted (owner, project thread 2026-12-15)
- Date: 2026-12-15
- Items: N3, N4, F5, L1a, M4, M5 (body-mask part), M15, M16, ICD rows `body_mask.yaml` and `extrinsics.yaml`,
  `h_stand_min`, `mask_*`, WP-M0-08, Gate Bậc 2

## Context
M5 asks for a calibrated 2D angular mask. It needs a stand, a motion procedure and values that have no
basis yet (grid step, window count, `mask_dr_veil`, `mask_theta_exc`), its validity rule guards only the
ground, and it cannot see spinning or flexing propellers. The owner (project thread, 2026-12-14/15):
body filtering and noise filtering are two different layers; body filtering is still needed; take the
simplest option if nothing better exists; losing some rays is acceptable; the LiDAR is not raised.

Alternatives looked at: the calibrated angular mask; a primitive-shape self-filter as in ROS
`robot_body_filter` (needs a geometry model and more code); a radius cut, as FAST-LIO configures for the
Mid-360 (`blind: 0.5`). None of the first two is simpler, and neither removes the need for a noise layer.

## Decision
1. **Body layer.** `masked(p) <=> |p - c_body| <= r_body`, a ball centred on the airframe, not on the
   LiDAR, so an off-centre mount does not widen the blind zone on the near side. `c_body` (in {L}) and
   `r_body_m` are physical dimensions of one airframe, stored in `extrinsics.yaml` with no default and no
   value in M15. The owner measures them: the radius reaches the farthest point of the airframe, propeller
   tips included, plus a margin for blade flex, mounting tolerance and range noise. Unset, non-finite or
   outside `(r_min, r_max)` blocks arming.
2. **Noise layer (separate).** Mixed, "glue" and weather returns are handled by the accepted tag set of
   M4. M6 gating only rejects filter residuals: the seed scan and the scans of `BOOTSTRAP` go into the map
   without it (M11), and a phantom that stays put while the vehicle hovers passes `N_prom`. So the tag set
   is the only barrier against airframe returns beyond `r_body`. It is not defined yet; it moves from
   milestone M3 to M2 (before S12) and becomes a TREO row only after a recording on the real sensor shows
   what each tag level removes, thin wires and poles (ENV-A) included.
3. **Removed:** `body_mask.yaml`, `body_mask_calib`, the calibration section of the spec,
   `h_stand_min` (DUYET), `mask_w_c`, `mask_h_min`, `mask_r_lim`, `mask_dr_veil`, `mask_theta_exc`,
   `mask_iou_min`. The point-noise model of M5 stays.
4. **Acceptance.** The Gate Bậc 2 item "body mask tool passes a SITL case (IoU >= 0.95)" is replaced by:
   unit tests (points inside the ball dropped, outside kept, unset or invalid values refused) and a SITL
   case with airframe geometry in which a valid but undersized radius must FAIL (body points enter the map).

## What is lost
- Every real object inside the ball. With an upright LiDAR at height `h` over flat ground the nearest
  ground return is at about `8.2 h` (lower field of view 7 degrees), so a level touch-down loses almost no
  ground rays unless the LiDAR is very low; strong tilt or an inverted mount loses more.
- The angular mask also dropped everything behind an arm or blade. A ball does not: a mixed return that
  lands outside it is only stopped by the tag set, which is **not verified**.
- The in-flight leak count of M16 goes away with `r_lim`. A radius set too small, or a new propeller, is
  then found only from raw points of an evaluation flight (`log_analyzer`), not in flight.
- A wrong unit (55 instead of 0.55) still passes the range check; the Boot Header records the values, and
  no upper limit is invented here.

## Consequences
- In this PR: spec text (N3, N4, L1, L1a, M4, M5, M15, M16, ICD rows, tool section, F5,
  repository layout, must-fail table, gate item, D-f), `params_m15.yaml`, implementation plan, and a
  register row `ASM-07` UNVERIFIED (due M2): with propellers spinning, returns beyond `r_body` caused by
  the airframe are rejected by the noise layer and do not enter the map. If false, add an angular mask.
  A hazard row for ghost obstacles that move with the vehicle is added with it.
- Later code PR: `body_mask_sha256` in the Boot Header (`mcap_writer`, `log_analyzer`, their tests) is
  replaced by `c_body` and `r_body_m`; `r_lim_leak_count` (also in `icd_structs.hpp`) and
  `N_r_lim_leak` are removed.
- WP-M0-08 (`#48`) shrinks to the radius cut and its tests; no calibration tool.
