#!/usr/bin/env bash
# Build PicaSim with our shear layer and crest compression (tools/picasim/) and put it in the unpacked AppImage.
# Run PicaSim once first (just picasim), which unpacks it. The stock program is kept as PicaSim.stock next to it.
# Needs git, cmake, ninja, g++ and the X11, GL and audio headers from "Linux Build" in PicaSim's README.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TAG=v1.9.2 # the patch and the AppImage are for this version
PS="$ROOT/external/picasim"; SRC="$PS/src"; BIN="$PS/squashfs-root/usr/bin"
[ -x "$BIN/PicaSim" ] || { echo "PicaSim is not unpacked yet: run 'just picasim' once" >&2; exit 1; }
for c in git cmake ninja g++; do command -v $c >/dev/null || { echo "$c is missing" >&2; exit 1; }; done
if [ "$(df --output=avail -k "$PS" | tail -1)" -lt 3000000 ]; then
  echo "less than 3 GB free on the disk with $PS" >&2; exit 1
fi
[ -d "$SRC" ] || git clone -q --depth 1 --branch $TAG https://github.com/Rowlhouse/PicaSim.git "$SRC"
cd "$SRC"
git submodule update -q --init --recursive --depth 1
git checkout -q $TAG -- source/PicaSim
git apply "$ROOT/tools/picasim/wind.patch"
cp "$ROOT/tools/picasim/dsoar_wind.h" source/PicaSim/
cmake --preset linux-x64 >/dev/null
cmake --build --preset linux-x64-release --target PicaSim
[ -e "$BIN/PicaSim.stock" ] || cp -p "$BIN/PicaSim" "$BIN/PicaSim.stock"
install -m 755 build/linux-x64/Release/PicaSim "$BIN/PicaSim.new"
mv "$BIN/PicaSim.new" "$BIN/PicaSim" # at once, also while PicaSim runs
echo "installed $BIN/PicaSim"
