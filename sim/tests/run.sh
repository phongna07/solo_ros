#!/bin/bash
# Simulation regression tests (sim/tests) in the amd64 solo image; no containers need to run.
#   bash sim/tests/run.sh [pytest args]
set -euo pipefail
repo="$(cd "$(dirname "$0")/../.." && pwd)"
docker run --rm --entrypoint bash \
  -v "$repo/ros2_ws/src:/ros2_ws/src:ro" -v "$repo/sim/tests:/sim/tests:ro" \
  solo_ros:humble-sim -c "source /ros2_ws/install/setup.bash && \
    cd /tmp && python3 -m pytest -p no:cacheprovider -q -rxX /sim/tests $*"
