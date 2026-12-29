# TODO
No warning when manual mode exited. Every tstate change should have a notice.

## P1
- Front side loop
- Handle sites with plateu (store cross-sections on FC?)

## P2
Learn wind direction based on crab vector/velocity
- Autodiscovery of ideal circuit for given wind dir/speed

## P3
- Simulate high wind + heavy glider for transonic speed testing



# Done

## P1
- [x] Get SITL running (`uv run pytest -m sitl`, `just sitl`)
- [x] Add sensor noise / imperfect data (`dsoar-sim --noise 1`)
- [x] Slow down and exit to steady state (DS switch to mid, `DS_EXIT_V`)
- [x] Clockwise/Counter direction control (`DS_DIRN`, optional switch `DS_DIR_FN`)

## P2
- [x] Improved PicaSim shear layer and compression zone physics (`just picasim-build`)
- [x] Transmitter call-outs from the sim: mode changes, alarms (USB serial mode, `radio/`)
- [x] Seek a DS entry with the switch at HIGH, and again after a failed one (`SEEK`)
- [x] Autonomous ridge soaring and landing approach (altitude loss) (`DS_RIDGE`, LAND switch `DS_LAND_FN`)
- [x] App or Glider GPS to terrain mesh (`just scenery walk`), area picked on a map (`just scenery pick`)
