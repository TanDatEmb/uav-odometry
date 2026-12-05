---
name: math-to-code
description: Turn a formula from M1–M16 into typed C++ with numeric checks and finite-difference Jacobian tests.
---

# Math to code

1. Copy the formula reference (section and equation) into a comment above the function. Do not
   copy numbers; use generated parameters.
2. Map every symbol to a typed variable: frame tag (`T_o_from_i`), time domain (`CoreTimeNs`), SI
   unit suffix. Perturbations follow M2: `R = R_hat * Exp(dtheta)`, others additive.
3. Write a numeric check of the formula against a hand-computed case (for example
   `c_H = P(|Z| <= 1.345) = 0.8214`, gravity at 10.8° ≈ 9.782 m/s²).
4. Jacobians: unit test against central finite differences, error at most 1e-6. Covariance
   re-anchoring (M10): preserved global quantities within 1e-9.
5. Fuzz the inputs with NaN, Inf and out-of-range values: the function returns an error code and
   never propagates NaN.
6. Angles go through `angle_diff`; symmetrise P after each update.
