# DS_* parameters (ds_soar.lua, table key 88)

Defaults live in `vehicle/scripts/modules/ds/fsm.lua` (`M.DEFAULTS`) and in `GLUE_DEFAULTS` in `ds_soar.lua`.
The parameter index order is fixed by `PARAM_ORDER` in `ds_soar.lua`. Only append new parameters at the end of that list.

| Param | Default | Meaning |
|---|---|---|
| ENABLE | 1 | 0 = script idle |
| MODE | 1 | 0 off · 1 shadow (compute and log, never take control) · 2 active |
| SW_FN | 300 | RC aux function of the 3-position DS switch (high DS, mid ridge soaring, after a slow-down EXIT if in the loop, low releases at once) |
| GPS_MIN | 6 | minimum GPS fix to engage or stay engaged (6 RTK fixed, 5 float, 3 3D) |
| STICK | 0.5 | roll/pitch stick deflection that releases control immediately |
| WX_USE | 0 | 0 = fly on onboard sensors only: loop along the crest normal, sized from the aircraft's own energy and airspeed (first loop at least for 2.7·VC), all wind checks off · 1 = require and use the ground-station wind (later stage) |
| WOVR_SPD / WOVR_DIR | 0 / 0 | manual wind override (m/s, deg from); 0 = use the ground station. Needs `WX_USE 1` |
| RATE_HZ | 50 | script update rate |
| VC, LDMAX | 16, 20 | airframe cruise (max L/D) speed m/s and (L/D)max: from glide tests |
| NMAX | 6 | load-factor limit on **commanded** lift (g). A sharp shear crossing adds its gust load on top: expect higher measured peaks |
| NPLAN | 4 | load factor the loop radius is sized for, at the expected airspeed. After a loop that peaked above NMAX + 1 the plan eases towards 3 (wider loop, less g, fewer loops per minute), then back once peaks are under NMAX |
| UNL_T | 0.2 | ease off this long (s) before the point where the previous loop's gust load peaked, to make room for it; 0 = off |
| DERATE | 0.8 | usable fraction of the wind (finite layer thickness) for the expected-speed estimate |
| NEXIT | 4 | load-factor limit during exit (lower when slow; finishing a loop first still uses NMAX) |
| RMIN, RMAX | 20, 90 | loop radius bounds, m |
| RSTEP, AZSTEP | 0.1, 5 | maximum change per loop: radius fraction (growth may be 3× this), azimuth deg |
| TILT | 30 | loop plane tilt from horizontal, deg (raised on the upwind side) |
| ZOFS | 1.0 | loop centre height above the crest = shear-layer estimate, m (`dsoar-logs` suggests it) |
| XOFS | 0 | loop centre distance downwind of the crest; 0 = R·cos(tilt) + XMARG |
| XMARG | 15 | extra downwind margin, m |
| DIRN | 1 | loop direction seen from above: 1 clockwise · -1 counter-clockwise · 0 auto, the direction the aircraft is already moving along the loop. Read at engagement only: a change while DS is active waits for the next engagement |
| DIR_FN | 0 | RC aux function of an optional 3-position direction switch that overrides DIRN (high clockwise, mid auto, low counter-clockwise); 0 = no switch. Use 301 (`RCx_OPTION 301`): the scripting functions are 300–307 and 300 is the DS switch. No reading from the switch = use DIRN |
| WMIN, WMAX | 5, 25 | (this row to DIR_MAX, and DERATE: only with `WX_USE 1`) wind range to engage or continue, m/s (after WK) |
| WK | 1.0 | station speed → upper-layer wind factor (`dsoar-logs` suggests it) |
| WX_TMO | 5 | wind message older than this = stale (no engagement), s |
| WX_GRACE | 10 | time allowed in LOOP with stale or out-of-range wind before exit, s |
| DIR_MAX | 30 | loop azimuth limited to ±this from the crest normal, deg |
| VMIN_X, VNE | 14, 75 | exit below or above this airspeed, m/s. Above the shear layer it also exits (`slow`) when pointing upwind less than 6 m/s faster than the headwind. Set VMIN_X per airframe, about 0.9·VC: DS engages from 1.3·VC, so 14 is too high below VC 11 |
| VMAX | 65 | speed governor: above this the loop is raised 1 m per loop |
| HMARG | 6 | terrain clearance (now, and predicted TPRED ahead) that triggers ABORT, m |
| TPRED | 0.6 | prediction horizon for the terrain check, s |
| EMARG | 4 | exit if 0.7·V²/2g + h_above_crest < EMARG (can't climb out) |
| EDROP, NEGLOOPS | 2, 3 | exit if loop-phase energy falls by > EDROP m per loop for NEGLOOPS loops |
| APP, CAPL, TAU | 0.8, 12, 0.35 | guidance: approach slope, minimum capture length m (grows as 2·APP·TAU·V), velocity-direction time constant s |
| ROLL_TC, KN, LIFTMIN | 0.25, 3, 0.3 | roll time constant s, load-error gain m, minimum lift (g) for lift-vector roll (fades in up to 3×). Lower ROLL_TC or higher KN brings back roll or pitch wobble |
| MAXLOOPS | 0 | exit after this many loops (0 = unlimited) |
| ECAP, EPATH | 0.25, 0.6 | capture tolerance; path-error exit (fractions of R) |
| CAPT_TMO | 15 | ENTRY timeout, s |
| EXIT_V | 1.4 | exit: airspeed to slow down to before handing over, × VC (at least 1.15·VMIN_X). Behind the crest at least 8 m/s over the headwind, fading to 2 m/s over it by 30 m upwind |
| EXIT_HMAX | 60 | exit: excess speed is traded for height up to this height above the crest, m. Keep it below the altitude fence. If still fast there, it flies level until slow or EXIT_TMO: a heavy, slippery airframe (L/D 30) in 12–14 m/s wind needs about 120 to get down to EXIT_V |
| RIDGE | 1 | 1 = ridge soaring: main switch at mid, while seeking a DS entry (again when the loop ends, up to 3 failures in a row), and after DS · 0 = none: mid slows down and hands back, high refuses if DS is not ready |
| LAND_FN | 302 | RC aux function of the 2-position LAND switch (`RCx_OPTION 302`); 0 = no switch. Needs a landing point in the site file |
| RDG_H | 40 | ridge soaring: height above the crest it does not go much over, m. Excess goes into speed, then it moves out of the lift |
| RDG_S | 15 | ridge soaring: distance upwind of the crest, m. Moves further out by itself when low, to keep 2·HMARG + 3 m from the slope |
| RDG_LEG | 140 | ridge soaring: leg length along the crest, m, centred on the crest point. The slope is taken to look like the surveyed profile all along it, and turns go up to 70 m past each end |
| LAND_H | 15 | LAND: height to hold above the landing point, m. Releases below half of it |
| EXIT_TMO | 20 | exit: hand over after this long at the latest, s |
| EXIT_H, EXIT_T, ABORT_T | 12, 8, 2 | exit: height above crest m that comes before slowing down. Health exits (`ekf`, `gps`, `rc`, `fence`, `overrun`) do not slow down: they level off below 2·EXIT_H and release still fast, wings level and heading upwind, after EXIT_T s at the latest. Maximum abort pull s |

Log messages:

| Message | Rate | Fields |
|---|---|---|
| `DSG` | 50 Hz, when active | St, Th, R, Er, En, Nc, Nm, Pc, Qc, Rc, Tas, H, Clr, Dt |
| `DSL` | per loop | N, V, E, Npk, R |
| `DSWX` | each wind message | W, Dir, Gst, W60, Sig, Seq, Fl, Ok |
| `DSA` | 25 Hz, always | S, H, Clr, Tas, VN, VE, VD, Q1–Q4, Nz: air data for `dsoar-logs` |

Named floats sent to the GCS: `DS_ST` (state), `DS_RDY` (ready), `DS_WAGE` (age of the wind data).
