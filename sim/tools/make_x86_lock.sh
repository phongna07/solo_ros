#!/bin/bash
# Generate sim/locks/mpc-py310-x86_64.lock from the versions pinned in the Pi lock
# (docker/mpc-py310-aarch64.lock, written by export_hardware.py of the simulation repo).
#
#   bash sim/tools/make_x86_lock.sh           # regenerate the x86 lock
#   bash sim/tools/make_x86_lock.sh --check   # only compare versions, exit 1 on any difference
#
# Every `name==version` of the aarch64 lock (direct and transitive) becomes a pin, so the
# x86 resolution cannot drift: only the wheel hashes differ between the two files.
set -euo pipefail

here="$(cd "$(dirname "$0")/../.." && pwd)"
arm="$here/docker/mpc-py310-aarch64.lock"
x86="$here/sim/locks/mpc-py310-x86_64.lock"

pins() { grep -E '^[A-Za-z0-9_.-]+==' "$1" | sed 's/ .*//' | tr '[:upper:]_' '[:lower:]-' | sort; }

check() {
  [[ -f $x86 ]] || { echo "missing $x86 (run sim/tools/make_x86_lock.sh)" >&2; return 1; }
  if ! diff <(pins "$arm") <(pins "$x86"); then
    echo "x86 lock differs from the Pi lock (< aarch64, > x86_64): run sim/tools/make_x86_lock.sh" >&2
    return 1
  fi
  echo "locks agree: $(pins "$arm" | wc -l) pinned packages"
}

if [[ ${1:-} == --check ]]; then
  check
  exit
fi

command -v uv >/dev/null || { echo "uv not found (https://docs.astral.sh/uv/)" >&2; exit 1; }
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
pins "$arm" > "$work/requirements.txt"
mkdir -p "$(dirname "$x86")"
{
  echo "# Simulation MPC container: Python 3.10 (Ubuntu 22.04 / ROS 2 Humble), Linux x86_64."
  echo "# Same versions as docker/mpc-py310-aarch64.lock (every pin, transitive included);"
  echo "# only the hashes differ. Regenerate with: bash sim/tools/make_x86_lock.sh"
} > "$work/header"
uv pip compile "$work/requirements.txt" --python-version 3.10 \
  --python-platform x86_64-manylinux_2_35 --generate-hashes --no-header \
  --no-annotate -o "$work/lock" --quiet
cat "$work/header" "$work/lock" > "$x86"
check
