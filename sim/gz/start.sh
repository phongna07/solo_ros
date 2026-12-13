#!/bin/bash
# Main process of the gz container: physics + N ArduCopter 4.5.3 SITL (+ LiDAR and ground truth).
#   SIM_PHYSICS=gazebo  Gazebo Harmonic world line_2obs, SITL --model JSON in lock-step, LiDAR
#                       through ros_gz_bridge + scan_restamp, ground truth on /sim/<uav>/ground_truth
#   SIM_PHYSICS=sitl    SITL's own quad model, no Gazebo and no LiDAR (MAVLink loop only, Phase 1)
# SITL -I<i> (i = 0..N-1) belongs to solo<i+1>:
#   serial0 -> udpclient <soloN IP>:14555   mavlink-router in that "Pi" (replaces the UART)
#   serial1 -> tcp:<5762 + 10 i>            virtual pilot (sim/scenario), like the RC / QGC
# Logs: runs/sim/gz/<date_time>/ (gz.log, sitl<i>.log, bridge.log, restamp.log, rtf in gz.log).
source /opt/ros/humble/setup.bash

physics=${SIM_PHYSICS:-gazebo}
n=${SIM_UAVS:-3}
IFS=, read -ra ips <<< "${SOLO_IPS:?}"
IFS=';' read -ra starts <<< "${SOLO_STARTS:?}"
run=/sim/runs/$(date +%Y%m%d_%H%M%S)
mkdir -p "$run"
ln -sfn "$(basename "$run")" /sim/runs/latest
pids=()

stop() {
  kill -TERM "${pids[@]}" 2>/dev/null
  wait "${pids[@]}" 2>/dev/null
  exit 0
}
trap stop TERM INT

# Home of SITL instance: the world origin, moved by its start XY when SITL flies its own model.
home() {  # x y
  python3 - "$1" "$2" <<'PY'
import math, os, sys
x, y = map(float, sys.argv[1:])
lat0, lon0 = float(os.environ["ORIGIN_LAT"]), float(os.environ["ORIGIN_LON"])
a, e2 = 6378137.0, 6.69437999014e-3          # WGS-84, same flat-earth model as solo_link
w = math.sqrt(1 - e2 * math.sin(math.radians(lat0)) ** 2)
lat = lat0 + math.degrees(y / (a * (1 - e2) / w ** 3))
lon = lon0 + math.degrees(x / (a / w * math.cos(math.radians(lat0))))
print(f"{lat:.9f},{lon:.9f},{os.environ['ORIGIN_ALT']},0")
PY
}

if [[ $physics == gazebo ]]; then
  models=$run/models
  includes=""
  bridge=$run/bridge.yaml
  : > "$bridge"
  for ((i = 0; i < n; i++)); do
    name=solo$((i + 1))
    IFS=, read -r x y <<< "${starts[i]}"
    mkdir -p "$models/$name"
    sed -e "s/@NAME@/$name/g" -e "s/@FDM_PORT@/$((9002 + 10 * i))/" \
      /sim/gz/models/quad_lidar/model.sdf.in > "$models/$name/model.sdf"
    sed -e "s/quad_lidar/$name/" /sim/gz/models/quad_lidar/model.config > "$models/$name/model.config"
    includes+="    <include><uri>model://$name</uri><name>$name</name><pose>$x $y 0.195 0 0 0</pose></include>"$'\n'
    cat >> "$bridge" <<EOF
- gz_topic_name: $name/scan_gz
  ros_topic_name: /sim/$name/scan_raw
  ros_type_name: sensor_msgs/msg/LaserScan
  gz_type_name: gz.msgs.LaserScan
  direction: GZ_TO_ROS
- gz_topic_name: /model/$name/pose
  ros_topic_name: /sim/$name/ground_truth
  ros_type_name: geometry_msgs/msg/PoseStamped
  gz_type_name: gz.msgs.Pose
  direction: GZ_TO_ROS
EOF
  done
  cat >> "$bridge" <<EOF
- gz_topic_name: /world/line_2obs/clock
  ros_topic_name: /sim/clock
  ros_type_name: rosgraph_msgs/msg/Clock
  gz_type_name: gz.msgs.Clock
  direction: GZ_TO_ROS
EOF
  python3 - "$run/line_2obs.sdf" "$includes" <<'PY'
import sys
out, includes = sys.argv[1:]
world = open("/sim/gz/worlds/line_2obs.sdf").read()
open(out, "w").write(world.replace("    <!-- UAVS -->\n", includes))
PY
  export GZ_SIM_RESOURCE_PATH=$models:${GZ_SIM_RESOURCE_PATH:-}
  if [[ ${SIM_GUI:-0} == 1 ]]; then
    gz sim -r -v 3 "$run/line_2obs.sdf" > "$run/gz.log" 2>&1 &
  else
    gz sim -s -r -v 3 --headless-rendering "$run/line_2obs.sdf" > "$run/gz.log" 2>&1 &
  fi
  pids+=($!)
  echo "start.sh: gz sim (pid $!), world $run/line_2obs.sdf"
  ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:="$bridge" \
    > "$run/bridge.log" 2>&1 &
  pids+=($!)
  python3 /sim/gz/scan_restamp.py --uavs "$n" > "$run/restamp.log" 2>&1 &
  pids+=($!)
fi

params=/opt/ardupilot/params/copter.parm
model=quad
if [[ $physics == gazebo ]]; then
  params+=,/opt/ardupilot/params/gazebo-iris.parm
  model=JSON
fi
params+=,/sim/config/sitl/common.parm,/sim/config/sitl/solo_control.parm
for ((i = 0; i < n; i++)); do
  IFS=, read -r x y <<< "${starts[i]}"
  # Gazebo sends world positions, so every SITL keeps the world origin as home.
  if [[ $physics == gazebo ]]; then h=$(home 0 0); else h=$(home "$x" "$y"); fi
  mkdir -p "$run/sitl$i"
  (cd "$run/sitl$i" && exec arducopter -I"$i" --model "$model" --speedup 1 \
     --sim-address=127.0.0.1 --home "$h" \
     --defaults "$params,/sim/config/sitl/solo$((i + 1)).parm" \
     --serial0 "udpclient:${ips[i]}:14555" --serial1 "tcp:$((5762 + 10 * i))" \
     > "$run/sitl$i.log" 2>&1) &
  pids+=($!)
  echo "start.sh: SITL -I$i (pid $!) home $h -> ${ips[i]}:14555, pilot tcp:$((5762 + 10 * i))"
done

sleep infinity &
pids+=($!)
wait "${pids[-1]}"
