# List recipes
default:
    @just --list

# Install dependencies, including plotting and the TUI
setup:
    uv sync --extra viz --extra tui

# Launch and watch the sims and the fleet from a terminal UI
tui:
    uv run --extra tui dsoar-tui

# Run tests, e.g. `just test tests/test_picasim.py`
test *args:
    uv run pytest {{ args }}

# Lint
lint:
    uv run ruff check .

# Expected loop and airspeed per wind
plan *args:
    uv run dsoar-plan {{ args }}

# Closed-loop sim, e.g. `just sim --W 10 --T 60`
sim *args:
    uv run dsoar-sim {{ args }}

# Closed-loop sim with a figure and replay in out/
plot *args:
    uv run --extra viz dsoar-sim --plot --animate out/ds.gif {{ args }}

# Fly in PicaSim, e.g. `just picasim 14 --T 60` (also reads TURB, GUST, PLANE)
picasim wind="11" *args:
    W={{ wind }} tools/run_picasim.sh {{ args }}

# Build PicaSim with our shear layer and crest compression, once; then all PicaSim flights use them
picasim-build:
    tools/build_picasim.sh

# Same as picasim, without a window
picasim-headless wind="11" *args:
    HEADLESS=1 W={{ wind }} tools/run_picasim.sh {{ args }}

# Fly every known aircraft in PicaSim, one after another, e.g. `just fleet 11 --T 60` (HEADLESS=1 for no window)
fleet wind="11" *args:
    #!/usr/bin/env bash
    trap 'exit 130' INT
    for p in $(uv run python -c "from dsoar.sim.picasim import AIRCRAFT; print(*AIRCRAFT)"); do
      echo "== $p"
      PLANE=$p W={{ wind }} tools/run_picasim.sh --csv out/fleet_$p.csv {{ args }} || true
    done

# Real places as PicaSim sceneries: add, pick (on a map), walk (GPS track), list, tune, e.g. `just scenery tune UtahRidge RDG_S=10,20 --save`
scenery *args:
    uv run dsoar-scenery {{ args }}

# List aircraft for PLANE=...: the ones with known settings, then all that PicaSim ships
planes:
    @echo "Ready to fly:"
    @uv run python -c "from dsoar.sim.picasim import AIRCRAFT; print(*sorted(AIRCRAFT), sep='\n')"
    @echo
    @echo "All in PicaSim (others need --vc and --ld):"
    @ls external/picasim/squashfs-root/usr/share/picasim/data/SystemSettings/Aeroplane | grep -v ^dsoar | sed 's/\.xml$//'

# ArduPilot SITL with MAVProxy, HEADLESS=1 for none (needs a built checkout at $AP or external/ardupilot)
sitl wind="10":
    W={{ wind }} tools/run_sitl.sh

# Ground wind bridge, e.g. `just wx --config my.yaml`
wx *args:
    uv run dsoar-wx {{ args }}

# Survey CSV -> ds_site.lua, e.g. `just site survey.csv --name mysite`
site *args:
    uv run dsoar-site {{ args }}

# Analyse flight logs
logs *args:
    uv run dsoar-logs {{ args }}
