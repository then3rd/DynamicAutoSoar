#!/usr/bin/env bash
# Fly the vehicle Lua in PicaSim, a third-party RC slope sim (https://github.com/Rowlhouse/PicaSim, free for
# noncommercial use). Download PicaSim-<version>-x86_64.AppImage from its releases into external/picasim first.
#
#   tools/run_picasim.sh [dsoar-picasim options]          e.g. --T 120 --set NMAX=5
#   W=14 TURB=0 GUST=0.2 HEADLESS=1 tools/run_picasim.sh  wind m/s, turbulence scale, gust fraction, no window
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PS="$ROOT/external/picasim"
W="${W:-11}"; TURB="${TURB:-1}"; GUST="${GUST:-0}"; PLANE="${PLANE:-Jart}"; SCENERY="${SCENERY:-MountainsDynamicSoaring3D}"
if ss -Hltnp "sport = :7777" | grep .; then
  echo "port 7777 is taken (above), probably by a leftover PicaSim: stop it first" >&2; exit 1
fi
cd "$PS"
if [ ! -d squashfs-root ]; then
  chmod +x PicaSim-*.AppImage
  ./PicaSim-*.AppImage --appimage-extract >/dev/null
fi
DATA="$PS/squashfs-root/usr/share/picasim/data"
ENVS="$DATA/SystemSettings/Environment"
sed -e "s/mWindSpeed=\"[^\"]*\"/mWindSpeed=\"$W\"/" -e "s/mTurbulenceAmount=\"[^\"]*\"/mTurbulenceAmount=\"$TURB\"/" \
    -e "s/mWindGustAmplitudeFraction=\"[^\"]*\"/mWindGustAmplitudeFraction=\"$GUST\"/" \
    "$ENVS/$SCENERY.xml" > "$ENVS/dsoar.xml"

# separate settings folder, so your own PicaSim settings are untouched
export XDG_DATA_HOME="$PS/home"
# the control socket is off by default; first runs copy the presets, later runs read settings.xml
sed -i 's/mEnableSocketController="0"/mEnableSocketController="1"/' "$DATA"/SystemSettings/Options/*.xml \
    $(find "$XDG_DATA_HOME" -name settings.xml 2>/dev/null)

LAUNCH=()
[ -n "${HEADLESS:-}" ] && LAUNCH=(xvfb-run -a -s "-screen 0 800x600x24")
mkdir -p "$ROOT/out"
setsid "${LAUNCH[@]}" ./squashfs-root/AppRun --plane "$PLANE" --scenery dsoar > "$ROOT/out/picasim.log" 2>&1 & pid=$!
# ignore a second Ctrl-C here: PicaSim survives the first kill and would keep the port
trap 'trap "" INT; kill -- -$pid 2>/dev/null; sleep 1; kill -9 -- -$pid 2>/dev/null || true' EXIT
cd "$ROOT"
uv run dsoar-picasim --data "$DATA" --scenery dsoar --plane "$PLANE" "$@"
