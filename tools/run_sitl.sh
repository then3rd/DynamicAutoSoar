#!/usr/bin/env bash
# P3/P4 software-in-the-loop: ArduPlane SITL + JSON ridge/6DOF physics + station emulator + wind bridge.
#
#   AP=~/src/ardupilot W=10 DIR=270 LEE=90 tools/run_sitl.sh
#
# Needs a built ArduPilot checkout (Tools/autotest/sim_vehicle.py, ./waf plane) at $AP, default
# external/ardupilot. In MAVProxy: arm, FBWA, throttle up (rc 3 1800) to climb above the crest upwind,
# throttle off, DS switch high (rc 9 2000). [UNVERIFIED end-to-end: JSON backend with Plane]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
AP="${AP:-$ROOT/external/ardupilot}"
W="${W:-10}"; DIR="${DIR:-270}"; LEE="${LEE:-90}"
LAT=35.0; LON=-118.0; ALT=1000
WORK="$ROOT/out/sitl"
mkdir -p "$WORK/scripts/modules"
cp "$ROOT/vehicle/scripts/ds_soar.lua" "$WORK/scripts/"
cp -r "$ROOT/vehicle/scripts/modules/." "$WORK/scripts/modules/"
uv run --project "$ROOT" python - <<EOF
from pathlib import Path
from dsoar.sim.gluesim import write_site
from dsoar.sim.windfield import RidgeWind
write_site(Path("$WORK/scripts/modules"), RidgeWind(dir_from=$DIR, lee_az=$LEE),
           {"lat": $LAT, "lon": $LON, "alt": $ALT})
EOF

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null || true; }
trap cleanup EXIT
uv run --project "$ROOT" python -m dsoar.sim.json_backend --W "$W" --dir-from "$DIR" --lee-az "$LEE" & pids+=($!)
uv run --project "$ROOT" python -m dsoar.sim.station_emu --W "$W" --dir-from "$DIR" --lee-az "$LEE" & pids+=($!)
uv run --project "$ROOT" dsoar-wx --driver udp_json --url udpin:127.0.0.1:14552 & pids+=($!)

cd "$WORK"
"$AP/Tools/autotest/sim_vehicle.py" -v ArduPlane -f plane --model JSON:127.0.0.1 \
  --custom-location="$LAT,$LON,$ALT,$(( (${DIR%.*} + 180) % 360 ))" \
  --add-param-file="$ROOT/vehicle/params/ds_common.parm" \
  --add-param-file="$ROOT/vehicle/params/ds_initial.parm" \
  --add-param-file="$ROOT/vehicle/params/ds_sitl.parm" \
  --out udp:127.0.0.1:14552 --map --console
