#!/usr/bin/env bash
# P3/P4 software-in-the-loop: ArduPlane SITL + JSON ridge/6DOF physics + station emulator + wind bridge.
#
#   AP=~/src/ardupilot W=10 DIR=270 LEE=90 tools/run_sitl.sh
#
# Needs a built ArduPilot checkout (./waf configure --board sitl && ./waf plane) at $AP, default
# external/ardupilot, and MAVProxy at $MAVPROXY, default external/ap-venv. In MAVProxy: arm, FBWA, throttle
# up (rc 3 1800) to climb above the crest upwind, throttle off, DS switch high (rc 9 2000).
# HEADLESS=1 leaves out MAVProxy: connect a GCS to udpin:127.0.0.1:14550. SPEEDUP=10 runs faster than real time.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
AP="${AP:-$ROOT/external/ardupilot}"
W="${W:-10}"; DIR="${DIR:-270}"; LEE="${LEE:-90}"
MAVPROXY="${MAVPROXY:-$ROOT/external/ap-venv/bin/mavproxy.py}"
LAT=35.0; LON=-118.0; ALT=0 # the 6DOF model flies in sea-level air, so EAS = TAS
WORK="${WORK:-$ROOT/out/sitl}"
[ -x "$AP/build/sitl/bin/arduplane" ] || { echo "no SITL build in $AP" >&2; exit 1; }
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
# DS_* parameters exist only once ds_soar.lua has added them, after --defaults is read: set them from Lua
P="$ROOT/vehicle/params"
{
  echo 'local t = {'
  awk '/^DS_/ { print "  {\"" $1 "\", " $2 "}," }' "$P/ds_initial.parm" "$P/ds_sitl.parm"
  cat <<'EOF'
}
local function set()
  for _, kv in ipairs(t) do
    if not param:set(kv[1], kv[2]) then return set, 200 end
  end
  gcs:send_text(6, "SITL: DS params set")
end
return set, 200
EOF
} >"$WORK/scripts/sitl_params.lua"

pids=()
cleanup() {
  # SITL exits (and flushes its log) only while the physics still answers, so it goes first
  if [ -n "${sitl:-}" ]; then
    kill "$sitl" 2>/dev/null || true
    for _ in {1..50}; do kill -0 "$sitl" 2>/dev/null || break; sleep 0.1; done
    kill -9 "$sitl" 2>/dev/null || true
  fi
  kill "${pids[@]}" 2>/dev/null || true
  wait
}
trap cleanup EXIT
trap 'exit 130' INT TERM
uv run --project "$ROOT" python -m dsoar.sim.json_backend --W "$W" --dir-from "$DIR" --lee-az "$LEE" & pids+=($!)
uv run --project "$ROOT" python -m dsoar.sim.station_emu --W "$W" --dir-from "$DIR" --lee-az "$LEE" & pids+=($!)
uv run --project "$ROOT" dsoar-wx --driver udp_json --url udpin:127.0.0.1:14552 >"$WORK/wx.log" 2>&1 & pids+=($!)

cd "$WORK"
"$AP/build/sitl/bin/arduplane" --wipe --model JSON:127.0.0.1 --speedup "${SPEEDUP:-1}" \
  --home "$LAT,$LON,$ALT,$(( (${DIR%.*} + 180) % 360 ))" \
  --defaults "$AP/Tools/autotest/models/plane.parm,$P/ds_common.parm,$P/ds_initial.parm,$P/ds_sitl.parm" \
  --serial0 udpclient:127.0.0.1:14550 --serial1 udpclient:127.0.0.1:14552 --serial2 none \
  >arduplane.log 2>&1 </dev/null & sitl=$!
if [ -n "${HEADLESS:-}" ]; then
  wait "$sitl"
else
  "$MAVPROXY" --master udpin:127.0.0.1:14550 --map --console
fi
