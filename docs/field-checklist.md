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
  - main switch to low (at once, from mid, high and LAND; mid keeps control and ridge soars),
  - a mode change,
  - stick deflection.
- [ ] **LAND switch** off. The site file has the landing point of today, and the main switch is low.
- [ ] Control surfaces respond correctly in FBWA.
- [ ] Avionics battery and BEC are good.

## Ladder
| Step | What | Pass criteria (from logs) |
|---|---|---|
| F0 | Manual and FBWA slope flying. AUTOTUNE. Airspeed ratio calibration. | No IMU clipping (`IMU` / `VIBE`). RTK holds fixed under 4–6 g. Baro vs GPS height divergence understood. ARSP healthy in fast passes. |
| F1 | Pilot-flown DS, `DS_MODE 1` (shadow). | `dsoar-logs` fits the shear layer: set `DS_ZOFS`, `DS_WK`. Shadow ENTRY/LOOP/EXIT reasons make sense. No false aborts. |
| F1a | Ridge soaring (main switch mid), `DS_MODE 2`. First with `DS_RDG_S` +20 m and in shadow. | Holds height, stays upwind of the crest, turns away from the hill. `DSG.Clr` ≥ 2·`HMARG`. Override drills. |
| F1b | LAND, first with `DS_LAND_H` 40. | Comes down by the landing point, says "holding: take over". LAND off goes back to ridge soaring. |
| F2 | Autonomous tilted circles **above** the crest in the wind (no shear), `DS_RIDGE 0`, `DS_NMAX 4`, `DS_ZOFS` +20 m. | Path RMS < 0.1 R. Override drills at altitude. Script `Dt` 99th percentile < 30 ms. |
| F3 | Autonomous DS: `DS_NMAX 6`, `DS_RMIN` large, `DS_MAXLOOPS 3`, then automatic exit. `DS_RIDGE 0` first, then 1. | Loop energy flat or rising (`DSL.E`). Clearance ≥ `HMARG` with margin. Exit slows to about `EXIT_V`·VC (faster in strong wind) and hands over level, upwind of the crest. Try it with the switch at mid too. Left at high it keeps seeking DS again after low-energy exits, and gives up after 3 failed entries in a row. |
| F4 | Raise `DS_NMAX` 6 → 8 → 10 → 12 and `DS_NPLAN` with it. Enable the governor (`DS_VMAX`). | Peak `Nm` ≤ NMAX + 1 away from the shear crossing. The crossing itself adds gust load on top: check it against the airframe limit at every step. Airframe and servos show no flutter or slop. |
| F5 | Sustained sessions (`DS_MAXLOOPS 0`). Adapt `ZOFS` in flight. Wind shifts. | Long-run stability. No false exits. |

## Abort and exit reasons (GCS text "DS: EXIT (…)" / "DS: ABORT (…)")
| Reason | What it means / what to check |
|---|---|
| `terrain` | Predicted or actual clearance below `HMARG`. Check the site survey, `ZOFS` and `TILT`. |
| `not ready: direction` | At engagement: slower than 2.1·VC and flying along the crest against the loop direction, which can end in the hill. Turn round or into the wind, or change the direction switch. It takes over by itself once ready; switch low to stay manual. |
| `not ready: far` / `not ready: high` | At engagement: too far upwind for the present speed, or too high and fast for a sensible first loop. Come closer or lower; it then takes over by itself. |
| `not ready: lee` / `not ready: no windward profile` | Ridge soaring: too far behind the crest, or the site file does not cover the windward slope. |
| `waiting for DS: …` | Ridge soaring until DS is possible: `low energy`, `direction` (this leg goes against the loop), `position` (too far along the crest), or a DS reason. |
| `…, 3 tries` | Three DS entries failed in a row, so it only ridge soars. Usually too little wind or energy. Switch to mid and high again to retry. |
| `low` | Ridge soaring or LAND: not enough lift. Released heading upwind: take over at once. |
| `slow` / `vne` | Airspeed outside `VMIN_X` / `VNE`, or for `slow` hardly faster than the headwind at the top of the loop. Too little wind, or a gust. |
| `energy falling` / `energy reserve` | The shear is too weak for this loop. Check `ZOFS` (loop not centred on the layer) and the wind. |
| `pilot` / `land switch` | Main switch moved to mid, or LAND on: slow down, then ridge soar or lose height. |
| `path error` | Tracking lost. Check gains, servo authority, and turbulence. |
| `wind` / `wind stale` / `wind low` / `wind high` | Only with `DS_WX_USE 1`: station or link problem, or the wind out of range. |
| `ekf` / `gps` / `rc` / `fence` / `overrun` | System health. Overrun means the script is running late, so check CPU load and `RATE_HZ`. |
