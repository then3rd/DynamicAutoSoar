#!/usr/bin/env bash
# Vendor the ArduPilot Lua MAVLink modules (and the scripting binding reference) from the pinned tag.
# The modules must match the firmware the script runs on.
set -euo pipefail
TAG="${AP_TAG:-Plane-4.7.3}"
BASE="https://raw.githubusercontent.com/ArduPilot/ardupilot/${TAG}/libraries/AP_Scripting"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST="$ROOT/vehicle/scripts/modules/MAVLink"
mkdir -p "$DEST" "$ROOT/vehicle/reference"
for f in mavlink_msgs.lua mavlink_msg_COMMAND_LONG.lua mavlink_msg_COMMAND_ACK.lua; do
  curl -fsSL "$BASE/modules/MAVLink/$f" -o "$DEST/$f"
done
curl -fsSL "$BASE/docs/docs.lua" -o "$ROOT/vehicle/reference/docs.lua"
echo "$TAG" > "$DEST/AP_TAG"
echo "vendored MAVLink Lua modules + docs.lua from $TAG"
