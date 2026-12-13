#!/bin/bash
# Replay a simulation bag (sim/run.sh scenario --bag) in RViz on a laptop, looping.
#
#   bash sim/tools/play_sim_bag.sh <bag_dir> [rate]        e.g. ... ~/bags/sim_20261213_180000_ideal_off 2
#   Tested with a 3-UAV bag only (2026-12-13).
#
# Needs Linux with X11 and either ROS 2 Humble (rviz2) installed, or Docker: then it builds and
# uses the image of docker/Dockerfile.viz (ros:humble + rviz2). Other OS: open the bag in
# Foxglove instead (sim/README.md "Ghi bag").
# Private ROS domain, localhost only: the replay never reaches a live fleet on the same network.
set -eo pipefail
bag="$(cd "${1:?usage: play_sim_bag.sh <bag_dir> [rate]}" && pwd)"
rate="${2:-1.0}"
repo="$(cd "$(dirname "$0")/../.." && pwd)"
[[ -f $bag/metadata.yaml ]] || { echo "$bag: no metadata.yaml (recording not closed?)" >&2; exit 1; }

# /tf_static and /sim/obstacles must be latched or RViz misses them
read -r -d '' qos <<'EOF' || true
/tf_static:
  history: keep_all
  durability: transient_local
  reliability: reliable
/sim/obstacles:
  history: keep_last
  depth: 1
  durability: transient_local
  reliability: reliable
EOF

replay='set -e
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
unset FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/humble/setup.bash
printf "%s\n" "$QOS" > /tmp/sim_bag_qos.yaml
ros2 bag play "$BAG" --loop --clock -r "$RATE" --qos-profile-overrides-path /tmp/sim_bag_qos.yaml &
play=$!
trap "kill $play 2>/dev/null" EXIT
ros2 run rviz2 rviz2 -d "$RVIZ" --ros-args -p use_sim_time:=true'

if [[ -x /opt/ros/humble/lib/rviz2/rviz2 ]]; then
  export PATH="$(echo "$PATH" | tr : '\n' | grep -v anaconda | paste -sd:)"
  QOS="$qos" BAG="$bag" RATE="$rate" RVIZ="$repo/sim/rviz/sim.rviz" bash -c "$replay"
elif command -v docker >/dev/null; then
  docker image inspect solo_viz >/dev/null 2>&1 \
    || docker build -t solo_viz -f "$repo/docker/Dockerfile.viz" "$repo"
  command -v xhost >/dev/null && xhost +local:docker >/dev/null || true
  docker run --rm -i $([[ -t 0 ]] && echo -t) --network none --ipc host -e DISPLAY="$DISPLAY" \
    -v /tmp/.X11-unix:/tmp/.X11-unix -v "$bag:/bag:ro" -v "$repo/sim/rviz:/rviz:ro" \
    -e QOS="$qos" -e BAG=/bag -e RATE="$rate" -e RVIZ=/rviz/sim.rviz \
    solo_viz bash -c "$replay"
else
  echo "neither ROS 2 Humble (rviz2) nor docker found: open the bag in Foxglove (sim/README.md)" >&2
  exit 1
fi
