# DynamicAutoSoar

Autonomous **leeside dynamic soaring**, ridge soaring and height loss for landing, for an RC glider on stock
**ArduPlane 4.7** firmware, with an onboard Lua controller. It flies on onboard sensors only. A wind station on the ridge crest is an optional later
stage, off by default (`DS_WX_USE 0`).

The glider flies near-circular loops in a plane tilted up toward the wind. Each loop crosses the
shear layer that separates from the crest twice:
- climbing upwind into the wind above the layer,
- descending downwind into the calm lee eddy below it.

Each crossing adds airspeed (Rayleigh cycle; Richardson 2012, `Dynamic soaring.pdf`).

```
 (optional, DS_WX_USE 1)
 ground station ──RS485/UDP──> dsoar-wx bridge ──MAVLink COMMAND_LONG 31010 (2 Hz)──> ArduPlane
   (crest mast)                 filter: W10, dir, gust, W60, σ                         ds_soar.lua
                                                                                         └ modules/ds/*  (pure Lua)
                                                                                              fsm · plan · guidance · ridge
 Python sim runs the same modules/ds/* Lua (Lua 5.3 via lupa) against a ridge shear-layer wind field
```

## Layout
| Path | What |
|---|---|
| `src/dsoar/planner/` | Paper equations (Eq. 1–9), parabolic polar, loop sizing under a g-limit (`dsoar-plan`) |
| `src/dsoar/sim/windfield.py` | Ridge, separated tanh shear layer, lee eddy, slope lift, OU gusts |
| `src/dsoar/sim/glider.py`, `closedloop.py` | Rate-tracking glider, closed loop with the vehicle Lua state machine (`dsoar-sim`) |
| `src/dsoar/sim/glider6dof.py`, `json_backend.py` | Moment-based 6DOF (spanwise strips in the shear), ArduPilot SITL JSON backend (`dsoar-json`) |
| `src/dsoar/sim/gluesim.py` | Runs the **real** `ds_soar.lua` on mocked ArduPilot bindings, with MAVLink wind messages |
| `src/dsoar/sim/picasim.py` | Flies the vehicle Lua in [PicaSim](https://github.com/Rowlhouse/PicaSim), an independent RC slope sim (`dsoar-picasim`, `tools/run_picasim.sh`) |
| `tools/picasim/` | Our wind for PicaSim: `dsoar_wind.h` and the patch that hooks it in (`tools/build_picasim.sh`) |
| `src/dsoar/ground/` | Wind bridge: drivers (Modbus RTU ultrasonic, NMEA MWV, UDP JSON for ESP32/sim, replay), filters, uplink (`dsoar-wx`) |
| `sites/` | Real places for PicaSim with their tuning (`dsoar-scenery`) |
| `src/dsoar/tools/` | `dsoar-site` (survey → `ds_site.lua`), `dsoar-logs` (per-loop table, shear-layer fit → `DS_ZOFS`, `DS_WK`) |
| `vehicle/scripts/` | `ds_soar.lua` (ArduPilot glue), `modules/ds/{geom,guidance,plan,ridge,site,fsm,wxlink}.lua`, vendored `MAVLink/` |
| `vehicle/params/` | `ds_common.parm` (required firmware settings), `ds_initial.parm` (first-flight DS_*), `ds_sitl.parm` |
| `docs/` | [paper notes](docs/paper-notes.md), [parameters](docs/params.md), [field checklist](docs/field-checklist.md) |

## Quick start
```bash
uv sync
uv run pytest                      # tests: paper tables, Lua modules, closed loop, glue, bridge, 6DOF, tools
uv run dsoar-plan --vc 16 --ld 20 --nmax 6           # what loop/airspeed to expect per wind
uv run dsoar-sim --W 10 --T 60                       # closed-loop DS with the vehicle Lua; CSV in out/
uv run dsoar-sim --W 10 --gust 0.15 --dir-sigma 10   # gusty
uv run dsoar-sim --W 10 --noise 1                    # realistic sensor errors (0 = ideal)
uv sync --extra viz && uv run dsoar-sim --W 10 --T 30 --plot --animate out/ds.gif   # figure + replay
W=11 tools/run_picasim.sh --T 120  # same Lua in PicaSim; put its Linux AppImage in external/picasim first
just picasim-build                 # once, after the first PicaSim run: adds our shear layer and crest compression, see below
SCENERY=UtahRidge just picasim 14 --rc   # a real place from sites/, see below (or a stock 3D scenery, by its file name)
just picasim 11 --rc               # fly PicaSim yourself with an RC transmitter on USB, see below
just tui                           # pick, launch and watch any of these sims in a terminal UI
just fleet 11 --T 60               # every aircraft in picasim.py AIRCRAFT, with a wobble score each
HEADLESS=1 tools/run_sitl.sh       # ArduPlane SITL; needs a built ArduPilot in external/ardupilot, see the script
tools/fetch_ap_lua.sh              # re-vendor MAVLink Lua modules for the firmware tag (Plane-4.7.3)
```
Sample result: 10 m/s wind, a glider with Vc 16 m/s and L/D 20, 6 g limit.
- Steady loops at 41–45 m/s (≈4.5× the wind) with a 45–53 m radius.
- Path error RMS ≈1% of the radius.
- Energy holds flat from loop to loop.
- The planner predicts 42 m/s for this case.

## Fly it yourself in PicaSim
`just picasim 11 --rc` takes a transmitter as a USB joystick (Linux; written for a RadioMaster Zorro with EdgeTX). Plug it in
first (radio already switched on) and choose "USB Joystick (HID)" on it. PicaSim starts paused, with the glider at the launch point.

| Channel | Use |
|---|---|
| CH1, CH2, CH4 | Aileron, elevator, rudder |
| CH5, 3-position | Main: low you fly, mid ridge soaring, high DS |
| CH6, 3-position | Loop direction, read at engagement: low counter-clockwise, mid automatic, high clockwise |
| CH7 | Launch: each flip to high throws the glider, also in flight or after a crash. Main switch low: you fly the launch; mid or high: automatic |
| CH8, 2-position | LAND: high loses height by the landing point and holds there (`--land=-40,0`: m downwind of the crest, m along it) |

On a Zorro, SB and SC are 3-position switches (CH5, CH6) SA is momentary (CH7) and SE is LAND (CH8). `edgetx_USB_DS.yml` is a ready-made model. Mix each as a plain switch source at
weight 100, so that down is high.

Aileron or elevator past half travel also releases DS. PicaSim pauses 2 s after touchdown until the next launch. The terminal shows state changes and why DS was refused. Launch with
the main switch at mid or high and hands off the sticks, and it climbs out, ridge soars and (high) goes on to DS by itself. After a
manual launch or a release the main switch must go low once before it engages; until then it says "still MANUAL". Ctrl-C ends the session and writes the CSV. For other
channels use e.g. `--channels=1,-2,4,5,6,7,8` (same order as the table, negative = reversed).

### The wind in PicaSim
PicaSim's own wind has no thin shear layer (the lee is only slowed, over its whole depth), and it slows the air in front of a crest without
speeding it up over the top. `just picasim-build` builds PicaSim 1.9.2 from source with `tools/picasim/dsoar_wind.h` (needs the
[Linux build packages](https://github.com/Rowlhouse/PicaSim#linux-build) and 3 GB of disk) and installs it in the unpacked AppImage. After that all PicaSim flights have:
- **Shear layer**: it separates at the crest and thickens downwind, over a calm lee with a weak reverse flow. Its turbulence is strongest inside it.
- **Compression**: potential flow over the hill along the wind, so slower air at the foot, faster over the crest, fading with height, and the lift that goes with it.
- **Wind speed** `W` is the wind 10 m above the launch point; far upwind it is weaker.

| Variable | Default | Meaning |
|---|---|---|
| `SHEAR` | 2 | layer thickness at the crest, m; 0 = PicaSim's own lee |
| `GROWTH` | 0.12 | its growth per m downwind |
| `SPEEDUP` | 1 | strength of the compression; 0 = PicaSim's own windward side and lift |

`SHEAR=0 SPEEDUP=0 just picasim 11` flies the original wind. The default scenery (and so `just fleet`) has its own tuning for our wind in
`tools/picasim/MountainsDynamicSoaring3D.toml`, used unless `SHEAR=0`; `--set` still wins. These are textbook values, not measured at any site. The compression is worked out in two
dimensions, so it is too strong over a lone knoll. PicaSim's licence allows noncommercial use only, also for this build.

### Real places
`sites/<name>.toml` stores a place (USA, USGS elevation) with its wind direction, launch point (also where you stand to watch) and DS tuning. Fly one with
`SCENERY=<name>`, or pick it as Site in `just tui`; its tuning then applies, and `--set` still wins.
The ground view is from the launch point, so choose one that sees the lee too (`launch`, `side`).
```bash
just scenery add MyRidge 40.3274 -111.9793 --wind-from 225         # pin on the crest; downloads the elevation
just scenery pick MyRidge                                          # or choose all that on a map in the browser, see below
just scenery walk MyRidge track.gpx --height 1.8                   # ground you walked with a GPS, see below
just scenery list
just scenery tune MyRidge --W 11,14                                # fly the stored tuning headless, side by side
just scenery tune MyRidge TILT=25,30,35 NPLAN=3,4 --W 14 --save    # try every combination, store the best
```
`add` warns if the pin is not on a crest that faces the wind. PicaSim must have run once before (`just picasim`). The `[params]` are DS params without `DS_`
([list](docs/params.md)). They are tuned to PicaSim's wind and the plane flown: a starting point for the aircraft there, not a
clearance to fly. Heights are NAVD88, so survey the site itself for `ds_site.lua`.

**Area:** `just scenery pick [name]` opens a map in the browser (needs internet). Drag the square over the area to simulate, 1 to 4 km a side, and set
the crest pin, launch point and wind. The grid always has 1025 x 1025 points, so a smaller area is finer: 2 m apart for 2 km, 1 m for 1 km. Preview shows
the relief and the section across the crest; Save writes the site file and keeps its `[params]`. A new name makes a new site, with its own tuning.
Tune again after changing the ground.

**Walked ground:** `just scenery walk <name> <file>` reads a GPX, a CSV (`lat,lon,alt`, optionally `acc` in m) or an ArduPilot `.bin` (carry the glider,
with `LOG_DISARMED 1`), and adds it to `sites/walks/<name>.csv`. Choose it under Walk in `pick` to use it. It corrects the USGS ground: fully within 5 m of the track,
fading out at 15 m, so walk lines less than 10 m apart. GPS and USGS heights have different zero levels, so the median offset of each track is
removed: include ground that has not changed. Use RTK: phone heights are usually worse than USGS lidar, and `walk` warns when the scatter is over 1 m.

### Call-outs on the radio
In USB serial mode the radio also speaks: launch, state changes, loop direction, why DS was refused, and alarms (low altitude, low
speed, ...). The sticks then arrive at about 20 Hz instead of joystick rate, so use joystick mode if hand flying feels laggy. Set up once
(EdgeTX 2.12 on a Zorro):

1. Copy `radio/SCRIPTS/FUNCTIONS/dsoar.lua` to `/SCRIPTS/FUNCTIONS/` on the SD card, which also needs a standard EdgeTX voice pack in `/SOUNDS/en`.
2. Load `edgetx_USB_DS.yml`, or add to your own model a special function: switch ON, Lua Script, `dsoar`, repeat ON.
3. SYS > Hardware > Serial ports: set USB-VCP to LUA.

Then choose "USB Serial (VCP)" instead of the joystick when plugging in; `--rc` finds either. The words are the nearest ones in the standard pack
(LOOP is "circle flight mode"); `STATE_CALLS` and `REASON_CALLS` in `src/dsoar/sim/picasim.py` choose the files.

## Vehicle install
1. Flash ArduPlane 4.7.x. Load `vehicle/params/ds_common.parm` (turns scripting on).
2. Copy to the SD card:
   - `vehicle/scripts/ds_soar.lua` → `APM/scripts/`
   - `vehicle/scripts/modules/` → `APM/scripts/modules/`
   - the site file from `dsoar-site survey.csv --name mysite` → `APM/scripts/modules/ds_site.lua`
3. Reboot and wait for "DS: ds_soar loaded". Only then load `vehicle/params/ds_initial.parm`: the `DS_*` parameters do not exist before the
   script has run, and values loaded earlier are lost. Refresh the parameters and check them. `DS_MODE` is 1 (**shadow**), also the script's own default: set 2 (**active**) only when you want it to fly.
4. Assign a 3-position switch to `RCx_OPTION 300` (main) and a 2-position one to `RCx_OPTION 302` (LAND). Optional: another 3-position one to
   `RCx_OPTION 301` with `DS_DIR_FN 301` for the loop direction. Put a `land` row in the survey CSV, or LAND is refused. Ridge soaring needs
   `profile` rows down the windward slope, to 45 m or more from the crest.
5. Optional, later stage: the wind station. Set `DS_WX_USE 1` and run `dsoar-wx --config my.yaml`. `uplink.url` points at mavlink-router or the MAVProxy `--out`.
   The bridge uses its own sysid (252) and sends no heartbeat.

The switches:

| Switch | Position | Does |
|---|---|---|
| Main | low | You fly. Always wins, at once |
| | mid | Ridge soaring, back and forth along the windward side |
| | high | Dynamic soaring. Until that is possible it ridge soars to seek an entry (`SEEK`), and the GCS says what it waits for |
| LAND | on | Loses height in S-turns by the landing point, then holds `DS_LAND_H` above it: "holding: take over". **It does not land** |
| | off | Back to what the main switch says |

How engagement and release work:
- **Engage:** fly FBWA, CRUISE or FBWB upwind above the crest, then use the main switch. After a release, and after boot, it must
  go low once first. A refusal shows as "not ready: …", for example "direction": slower than 2.1·VC and flying along the crest against the loop direction.
  **It keeps trying while the switch is up and takes over by itself once ready** (not while a stick is deflected): switch low to stay manual.
- **Ridge soaring to DS:** it waits for enough height, dives for speed on a leg in the loop direction, and enters by the
  crest point: on any heading above 1.6·VC and 10 m, else flying along the crest. This can be a minute after you switch high. In weak lift it never gets there and keeps soaring.
- **Failed entry:** if DS ends before a full loop (slow, capture timeout, path error, energy reserve), it seeks another entry,
  up to 3 failures in a row. Then it ridge soars ("slow, 3 tries") until the switch has left high. Not with `DS_RIDGE 0`.
- **No lift:** below the crest (LAND: below half of `DS_LAND_H`) it turns upwind and releases ("low").
- **Direction:** `DS_DIRN` 1 clockwise (default), -1 counter-clockwise, 0 automatic from the approach; the optional switch overrides it
  (high, low, mid). It is fixed at engagement, and the GCS shows it.
- **Exit:** switch mid, or LAND on. The aircraft leaves the loop upwind, trades its excess speed for height and is in a steady glide
  at about 1.4·VC, faster in strong wind, after 20 s at the latest. Then it ridge soars, or with `DS_RIDGE 0` releases. `DS_MAXLOOPS` and low-energy exits do the
  same. With the switch still high it then seeks DS again, except after a terrain abort, overspeed or `DS_MAXLOOPS`: those need the switch to leave high.
  Too deep in the lee to ridge soar, it goes straight back into the loop if above 30 m, else releases until you have flown it out. Health exits (EKF, GPS, RC, fence, overrun)
  only climb out and level off upwind, so they release still fast.
- **Release:** happens instantly on switch low, any mode change or stick deflection, also during an exit.
  The firmware also drops scripted control if the script stops sending commands for 1 s.

## Status
| Phase | State |
|---|---|
| P0 scaffolding, P1 planner | done |
| P2 closed-loop guidance | done: sustained loops, all exit/abort paths tested |
| Vehicle glue | done, tested on mocked bindings (incl. MAVLink decode/ACK, shadow mode, missing site) |
| P4 bridge | done, tested end-to-end over UDP MAVLink |
| P3 SITL | done: ArduPlane 4.7.3 flies the real `ds_soar.lua` on the 6DOF physics, 6 loops at ~41 m/s in 10 m/s wind (`tools/run_sitl.sh`, `uv run pytest -m sitl`) |
| P5 bench/HIL, P6 field ladder | not started. See [field checklist](docs/field-checklist.md) |

Unverified, to settle in SITL, bench or field testing:
- The Lua update rate on an H7.
- u-blox RTK under high g.
- EKF behaviour in strong shear (fine in SITL at 10 m/s wind, not tried stronger).
- Flaps/crow under scripted control.
- The output rate of the chosen anemometer.
