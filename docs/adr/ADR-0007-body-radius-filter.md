# ADR-0007: filter the airframe with a radius cut; noise filtering stays separate

- Status: Proposed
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
1. **Body layer.** `masked(p) <=> r <= r_body`, `r` from the LiDAR origin. `r_body_m` is a physical
   dimension of one airframe, stored in `extrinsics.yaml` with no default and no value in M15. The owner
   measures it: farthest point of the airframe, propeller tips included, plus a margin for blade flex,
   mounting tolerance and range noise. Unset, non-finite or outside `[r_min, r_max)` blocks arming.
2. **Noise layer (separate).** Mixed, "glue" and weather returns are handled by the accepted tag set in
   M4 and the point-to-plane gating of M6. The tag set is not defined yet; it becomes a TREO row only
   after a recording on the real sensor shows what each tag level removes, including thin wires and poles.
3. **Removed:** `body_mask.yaml`, `body_mask_calib`, the calibration section of the spec,
   `h_stand_min` (DUYET), `mask_w_c`, `mask_h_min`, `mask_r_lim`, `mask_dr_veil`, `mask_theta_exc`,
   `mask_iou_min`. The point-noise model of M5 stays.
4. **Acceptance.** The Gate Bậc 2 item "body mask tool passes a SITL case (IoU >= 0.95)" is replaced by:
   unit tests (`r <= r_body` dropped, `r > r_body` kept, unset or invalid `r_body` refused) and a SITL
   case with airframe geometry in which `r_body = 0` must FAIL (body points enter the map).

## What is lost
- Every real object closer than `r_body` in any direction, including close ground at touch-down when the
  LiDAR sits low. An off-centre LiDAR widens the blind ball on the near side.
- The angular mask also dropped everything behind an arm or blade. A radius cut does not: a mixed return
  that lands beyond `r_body` is only stopped by the noise layer. This is **not verified**.

## Consequences
- After acceptance, in this PR: spec text (N3, N4, L1, L1a, M4, M5, M15, M16, ICD rows, tool section, F5,
  repository layout, must-fail table, gate item, D-f), `params_m15.yaml`, implementation plan, and a
  register row `ASM-07` UNVERIFIED (due M2): with propellers spinning, returns beyond `r_body` caused by
  the airframe are rejected by the noise layer and do not enter the map. If false, add an angular mask.
- Later code PR: `body_mask_sha256` in the Boot Header (`mcap_writer`, `log_analyzer`, their tests) is
  replaced by `r_body_m`; `r_lim_leak_count` and `N_r_lim_leak` are removed.
- WP-M0-08 (`#48`) shrinks to the radius cut and its tests; no calibration tool.
