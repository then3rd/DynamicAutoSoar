# Notes on Richardson (2012), "High-Speed Dynamic Soaring", RC Soaring Digest

## The model
The Rayleigh cycle uses two horizontal layers: calm below, wind W above. A thin shear layer separates them.
- Each crossing raises airspeed by ΔV = W.
- Drag removes the same amount over each half loop.
- Energy-neutral flight therefore requires ΔV(V, t) = W.

| Eq. | Quantity |
|---|---|
| 2 | V/Vz = 2(L/D)max / ((V/Vc)² + (Vc/(V cosφ))²) |
| 3 | cosφ = 1/√((2πV/gt)² + 1); load factor n = 1/cosφ ≈ 2πV/(gt) |
| 4 | ΔV = gt/(4(L/D)max) · [(V/Vc)² + (Vc/V)² + (2πVc/gt)²] |
| 5 | t_opt = (2πVc/g)/√((V/Vc)² + (Vc/V)²) (exact minimiser of Eq. 4) |
| 6 | t_opt ≈ 2πVc²/(gV) |
| 7, 8 | W_min = πV/(L/D)max; V_max = (L/D)max·W/π (≈10 W at L/D = 31.4) |
| 9 | d_opt = 2Vc²/g (independent of V); loop diameter d = Vt/π |

These are implemented in `src/dsoar/planner/rayleigh.py`, and the onboard version is `plan.v_expected` in Lua.
`tests/test_planner_paper.py` checks them against Tables 1 and 2.

## Discrepancies found in the paper
Recomputing the paper's numbers from its own equations turns up three mismatches. The tests assert the recomputed values.

| Item | Paper | Eq. 4 | Note |
|---|---|---|---|
| Table 2, V = 500 mph, t = 3.0 s, Vc = 45: W_min | 78 mph | 74.4 mph | The paper's own V/W column (6.7) agrees with 74.4 |
| Table 2, V = 500 mph, t = 2.0 s, Vc = 55: W_min | 53 mph | 50.5 mph | The paper's V/W (9.9) agrees with 50.5 |
| Table 2, 500 mph / 3 s: bank angle | 88.0° | 88.8° | |
| Text: W = 50 mph, t = 3 s, unballasted | 370 mph (520 ft) | 395 mph (553 ft) | The ballasted value (450 mph, 630 ft) agrees |

## What changes for an autonomous, modest-speed glider
- **The load-factor limit sets the loop, not t_opt.** At n ≤ 6–12 g the loop period is set by the g-limit for V ≳ 2.5 Vc. The planner takes t = max(t_opt, t_n, t_min). Speed then comes out at about 4–5× the wind instead of 10×.
- **A real layer has finite thickness.** The paper estimates ~80% of the two-layer airspeed for a linear shear. `DS_DERATE` (default 0.8) applies this, and `dsoar-logs` fits the real layer from flight data.
- **Guidance is ground-referenced.** The loop is fixed to the ground at the layer, which sits on the ridge. Lift-vector pointing uses the body x-axis as the air-velocity direction: the EKF wind estimate lags far too much across a layer only metres thick.
