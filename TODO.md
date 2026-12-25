# TODO

## P1
- Front side loop

## P2
- App or Glider GPS to terrain mesh
- Autodiscovery of ideal circuit for given wind dir/speed
- Improved PicaSim shear layer and compression zone physics?

## P3
- Simulate high wind + heavy glider for transonic speed testing



# Done

## P1
- [x] Get SITL running (`uv run pytest -m sitl`, `just sitl`)
- [x] Add sensor noise / imperfect data (`dsoar-sim --noise 1`)
- [x] Slow down and exit to steady state (DS switch to mid, `DS_EXIT_V`)
- [x] Clockwise/Counter direction control (`DS_DIRN`, optional switch `DS_DIR_FN`)

## P2
- [x] Autonomous ridge soaring and landing approach (altitude loss) (`DS_RIDGE`, LAND switch `DS_LAND_FN`)
