#!/bin/bash
# Main process of a simulated Pi (sim/compose.yml, services solo1..3).
# 1. /autostart.sh exactly as on the Pi (AUTOSTART=bridge): colcon build, mavlink-routerd
#    reading MAVLINK_SOURCE (SITL serial0 over UDP instead of the UART), solo_bridge.
# 2. SIM_MPC=1: the MPC launch that scripts/mpc_pi.sh starts on the Pi (controller + solo_link,
#    swarm setpoint), with the sim fleet/field. Started on the ground, disarmed, so the origin latches.
# Logs: runs/sim/<soloN>/autostart/*.log and runs/sim/<soloN>/mpc/<date_time>.log
source /opt/ros/humble/setup.bash

/autostart.sh &
autostart=$!
mpc=

stop() {
  if [[ -n $mpc ]]; then
    kill -INT "$mpc" 2>/dev/null
    wait "$mpc"
  fi
  kill -TERM "$autostart" 2>/dev/null
  wait "$autostart"
  exit 0
}
trap stop TERM INT

if [[ ${SIM_MPC:-1} == 1 ]]; then
  # The launch needs the packages autostart.sh has just rebuilt from the mounted src/.
  for _ in $(seq 120); do
    pgrep -f 'solo_bridge bridge.launch.py' >/dev/null && break
    sleep 0.5
  done
  source /ros2_ws/install/setup.bash
  if [[ ${SIM_UAVS:-3} == 1 ]]; then
    fleet=/sim/config/sim_fleet_1.yaml field=/sim/config/sim_field_1.yaml
  else
    fleet=/sim/config/sim_fleet.yaml field=/sim/config/sim_field.yaml
  fi
  name=$(date +%Y%m%d_%H%M%S)
  mkdir -p /ros2_ws/runs/mpc
  ros2 launch solo_mpc_hardware solo.launch.py fleet:="$fleet" scenario:="$field" \
    settings:=/sim/config/sim_settings.yaml uav_name:="${UAV_NAME:?}" \
    run_dir:="/ros2_ws/runs/mpc/$name" > "/ros2_ws/runs/mpc/$name.log" 2>&1 &
  mpc=$!
  echo "solo_start: MPC for ${UAV_NAME} on /${SOLO_NAME} (pid $mpc), log runs/mpc/$name.log"
fi

sleep infinity &
wait $!
