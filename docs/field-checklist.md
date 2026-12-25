# Field test ladder and checklist

Each step is gated on a log review of the previous one. Never skip a step. Raise only one limit at a time.

## Site and ground setup (every session)
- [ ] **Site:** nobody in the lee or downwind zone. Visual line of sight. Local rules and permissions in place.
- [ ] **Survey:** `ds_site.lua` matches today's site. If the crest point or lee profile was resurveyed, regenerate it with `dsoar-site`.
- [ ] **Wind station** (only with `DS_WX_USE 1`; otherwise check the wind by hand, the script does not):
  - [ ] Mast 2–3 m on the crest.
  - [ ] North mark aligned, or `mast_offset_deg` set.
  - [ ] Bridge shows `OK`, ≥ 2 Hz, with acks and RTT < 300 ms.
- [ ] **RTK:** base surveyed in. RTCM injected. Aircraft shows RTK fixed (`GPS_MIN 6`).
- [ ] **Geofence:** polygon (excluding the lee terrain below the lowest loop) plus an altitude fence. Fence enabled.
- [ ] **Parameter audit on the aircraft:** `DS_MODE`, `DS_NMAX`, `DS_MAXLOOPS` and `DS_HMARG` match this step of the ladder.

## Preflight (every flight)
- [ ] GCS shows "DS: site <name>, crest NED …" and the crest NED looks plausible.
- [ ] `DS_WAGE` < 1 s (only with `DS_WX_USE 1`). `DS_RDY` = 1 when the aircraft is above the crest, upwind, in FBWA.
- [ ] **Loop direction** (`DS_DIRN`, or the direction switch if `DS_DIR_FN` is set) suits the site and the approach. On engagement the GCS
  shows "DS: turning clockwise" or "DS: turning counter-clockwise" (seen from above). A change takes effect at the next engagement only.
- [ ] **Override drill:** each of the following releases control and the GCS shows "DS: released (…)":
  - DS switch high → low (at once; high → mid first slows down, GCS shows "DS: EXIT (pilot)"),
  - a mode change,
  - stick deflection.
- [ ] Control surfaces respond correctly in FBWA.
- [ ] Avionics battery and BEC are good.

## Ladder
| Step | What | Pass criteria (from logs) |
|---|---|---|
| F0 | Manual and FBWA slope flying. AUTOTUNE. Airspeed ratio calibration. | No IMU clipping (`IMU` / `VIBE`). RTK holds fixed under 4–6 g. Baro vs GPS height divergence understood. ARSP healthy in fast passes. |
| F1 | Pilot-flown DS, `DS_MODE 1` (shadow). | `dsoar-logs` fits the shear layer: set `DS_ZOFS`, `DS_WK`. Shadow ENTRY/LOOP/EXIT reasons make sense. No false aborts. |
| F2 | Autonomous tilted circles **above** the crest in the wind (no shear), `DS_NMAX 4`, `DS_ZOFS` +20 m. | Path RMS < 0.1 R. Override drills at altitude. Script `Dt` 99th percentile < 30 ms. |
| F3 | Autonomous DS: `DS_NMAX 6`, `DS_RMIN` large, `DS_MAXLOOPS 3`, then automatic exit. | Loop energy flat or rising (`DSL.E`). Clearance ≥ `HMARG` with margin. Exit slows to about `EXIT_V`·VC and hands over level, upwind of the crest. Try it with the switch at mid too. |
| F4 | Raise `DS_NMAX` 6 → 8 → 10 → 12 and `DS_NPLAN` with it. Enable the governor (`DS_VMAX`). | Peak `Nm` ≤ NMAX + 1 away from the shear crossing. The crossing itself adds gust load on top: check it against the airframe limit at every step. Airframe and servos show no flutter or slop. |
| F5 | Sustained sessions (`DS_MAXLOOPS 0`). Adapt `ZOFS` in flight. Wind shifts. | Long-run stability. No false exits. |

## Abort and exit reasons (GCS text "DS: EXIT (…)" / "DS: ABORT (…)")
| Reason | What it means / what to check |
|---|---|
| `terrain` | Predicted or actual clearance below `HMARG`. Check the site survey, `ZOFS` and `TILT`. |
| `not ready: far` / `not ready: high` | At engagement: too far upwind for the present speed, or too high and fast for a sensible first loop. Come closer or lower, then switch low and high again. |
| `slow` / `vne` | Airspeed outside `VMIN_X` / `VNE`. Too little wind, or a gust. |
| `energy falling` / `energy reserve` | The shear is too weak for this loop. Check `ZOFS` (loop not centred on the layer) and the wind. |
| `pilot` | DS switch moved to mid: slow down, then release. |
| `path error` | Tracking lost. Check gains, servo authority, and turbulence. |
| `wind` / `wind stale` / `wind low` / `wind high` | Only with `DS_WX_USE 1`: station or link problem, or the wind out of range. |
| `ekf` / `gps` / `rc` / `fence` / `overrun` | System health. Overrun means the script is running late, so check CPU load and `RATE_HZ`. |
