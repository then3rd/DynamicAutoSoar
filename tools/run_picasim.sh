#!/usr/bin/env bash
# Fly the vehicle Lua in PicaSim, a third-party RC slope sim (https://github.com/Rowlhouse/PicaSim, free for
# noncommercial use). The first run downloads its AppImage (130 MB) into external/picasim.
#
#   tools/run_picasim.sh [dsoar-picasim options]          e.g. --T 120 --set NMAX=5
#   SCENERY=UtahRidge tools/run_picasim.sh               a place from sites/ with its tuning, or a stock 3D scenery
#   W=14 TURB=0 GUST=0.2 HEADLESS=1 tools/run_picasim.sh  wind m/s, turbulence scale, gust fraction, no window
#   SHEAR=2 GROWTH=0.12 SPEEDUP=1 tools/run_picasim.sh    our wind, see tools/build_picasim.sh: shear layer thickness at the
#                          crest m, its growth per m downwind, compression over the crest; SHEAR=0 SPEEDUP=0: PicaSim's own
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PS="$ROOT/external/picasim"
W="${W:-11}"; TURB="${TURB:-1}"; GUST="${GUST:-0}"; SHEAR="${SHEAR:-2}"; GROWTH="${GROWTH:-0.12}"; SPEEDUP="${SPEEDUP:-1}"; PLANE="${PLANE:-Jart}"; SCENERY="${SCENERY:-MountainsDynamicSoaring3D}"
RUN="${RUN:-}" # suffix for this run's files, for runs side by side (dsoar-scenery tune)
if ss -Hltnp "sport = :7777" | grep .; then
  echo "port 7777 is taken (above), probably by a leftover PicaSim: stop it first" >&2; exit 1
fi
mkdir -p "$PS"; cd "$PS"
if [ ! -d squashfs-root ]; then
  if ! compgen -G "PicaSim-*.AppImage" >/dev/null; then
    APP=PicaSim-1.9.2-x86_64.AppImage # same version as TAG in build_picasim.sh
    echo "downloading $APP"
    curl -fL -o "$APP.part" "https://github.com/Rowlhouse/PicaSim/releases/download/v1.9.2/$APP"
    echo "c3b77ad6b478209c6e3dd9065fc23dcf9c7be0f73cccec6cbd7554f933f7389e  $APP.part" | sha256sum -c -
    mv "$APP.part" "$APP"
  fi
  chmod +x PicaSim-*.AppImage
  ./PicaSim-*.AppImage --appimage-extract >/dev/null
fi
DATA="$PS/squashfs-root/usr/share/picasim/data"
ENVS="$DATA/SystemSettings/Environment"
PLANES="$DATA/SystemSettings/Aeroplane"; FLOWN="$PLANE"
if [ -f "$ROOT/sites/$SCENERY.toml" ]; then
  uv run dsoar-scenery install "$SCENERY"
  # PicaSim's reset adds the throw offset to the last launch point, so every relaunch would creep along the slope.
  # Release at 4 m: from a flat crest a throw at the usual 1.3 m often sinks into the grass.
  sed -E -e 's/(mLaunch(Forwards|Left))="[^"]*"/\1="0"/' -e 's/mLaunchUp="[^"]*"/mLaunchUp="4"/' \
      "$PLANES/$PLANE.xml" > "$PLANES/dsoar$RUN.xml"
  FLOWN="dsoar$RUN"
  set -- --site "$ROOT/sites/$SCENERY.toml" "$@"
fi
sed -e "s/mWindSpeed=\"[^\"]*\"/mWindSpeed=\"$W\" mShearLayerThickness=\"$SHEAR\" mShearLayerGrowth=\"$GROWTH\" mCrestSpeedup=\"$SPEEDUP\"/" -e "s/mTurbulenceAmount=\"[^\"]*\"/mTurbulenceAmount=\"$TURB\"/" \
    -e "s/mWindGustAmplitudeFraction=\"[^\"]*\"/mWindGustAmplitudeFraction=\"$GUST\"/" \
    "$ENVS/$SCENERY.xml" > "$ENVS/dsoar$RUN.xml"

if ! grep -q mCrestSpeedup squashfs-root/usr/bin/PicaSim; then
  echo "flying PicaSim's own wind: for the shear layer and crest compression run 'just picasim-build'"
elif [ "$SHEAR" != 0 ] && [ -f "$ROOT/tools/picasim/$SCENERY.toml" ]; then # a stock scenery tuned for our wind
  set -- --site "$ROOT/tools/picasim/$SCENERY.toml" "$@"
fi

# separate settings folder, so your own PicaSim settings are untouched
export XDG_DATA_HOME="$PS/home$RUN"
# the control socket is off by default; first runs copy the presets, later runs read settings.xml
sed -i 's/mEnableSocketController="0"/mEnableSocketController="1"/' "$DATA"/SystemSettings/Options/*.xml \
    $(find "$XDG_DATA_HOME" -name settings.xml 2>/dev/null)

LAUNCH=()
[ -n "${HEADLESS:-}" ] && LAUNCH=(xvfb-run -a -n "${XVFB_NUM:-99}" -s "-screen 0 800x600x24")
mkdir -p "$ROOT/out"
setsid "${LAUNCH[@]}" ./squashfs-root/AppRun --plane "$FLOWN" --scenery "dsoar$RUN" > "$ROOT/out/picasim$RUN.log" 2>&1 & pid=$!
# ignore a second Ctrl-C here: PicaSim survives the first kill and would keep the port
trap 'trap "" INT; kill -- -$pid 2>/dev/null; sleep 1; kill -9 -- -$pid 2>/dev/null || true' EXIT
cd "$ROOT"
uv run dsoar-picasim --data "$DATA" --scenery "dsoar$RUN" --plane "$PLANE" "$@"
