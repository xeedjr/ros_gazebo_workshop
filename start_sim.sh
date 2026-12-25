#!/usr/bin/env bash
set -euo pipefail

xhost +local:

# Optional: pass ardupilot.launch.py args directly, e.g.
#   ./start_sim.sh rtabmap_gps:=false
# They are forwarded via SIM_LAUNCH_ARGS (compose.sim.yaml defaults it to
# rtabmap_gps:=true; set SIM_LAUNCH_ARGS="" to start Phase 1 only).
if [ "$#" -gt 0 ]; then
    export SIM_LAUNCH_ARGS="$*"
fi

docker compose -f compose.sim.yaml up