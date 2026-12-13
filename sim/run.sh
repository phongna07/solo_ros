#!/bin/bash
# ArduPilot SITL + Gazebo simulation of the Solo fleet, running the Pi image (docs/sim_plan.md).
#
#   bash sim/run.sh build                       # x86 lock check, image solo (amd64) + gz
#   bash sim/run.sh up [--net ideal|field|degraded] [--cpu on|off] [--gui]
#                      [--uavs 1|3] [--physics gazebo|sitl] [--no-mpc]
#   bash sim/run.sh check [--uav N]             # Phase 1: MAVLink loop + ArduCopter GUIDED timeouts
#   bash sim/run.sh scenario [--interactive] [--timeout S] [--bag]   # virtual pilot + START + PASS/FAIL
#                                               # --bag: rosbag in runs/sim/gcs/bags/ (README)
#   bash sim/run.sh commander                   # swarm_commander (curses) in the gcs container
#   bash sim/run.sh status                      # containers, links, RTF
#   bash sim/run.sh down
#
# Settings: sim/.env.sim. Logs: runs/sim/<container>/ (gz: runs/sim/gz/latest/).
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
repo="$(cd "$here/.." && pwd)"
compose() { docker compose --env-file "$here/.env.sim" -f "$here/compose.yml" "$@"; }
set -a; source "$here/.env.sim"; set +a
state="$repo/runs/sim/.up.env"     # options of the last `up`, reused by scenario/status

usage() { sed -n '2,14p' "$0"; exit 2; }

services() {  # services for N UAVs (gz, solo1..N, gcs + their netem sidecars)
  local list="gz gcs netem-gcs" i
  for ((i = 1; i <= $1; i++)); do list+=" solo$i netem-solo$i"; done
  echo "$list"
}

cmd=${1:-}; shift || true
case "$cmd" in
  build)
    bash "$here/tools/make_x86_lock.sh" --check
    compose build solo1 gz netem-gcs
    ;;

  up)
    net=$NET_PROFILE cpu=off gui=0 uavs=$SIM_UAVS physics=$SIM_PHYSICS mpc=1
    while (($#)); do
      case "$1" in
        --net) net=${2:?}; shift 2 ;;
        --cpu) cpu=${2:?}; shift 2 ;;
        --gui) gui=1; shift ;;
        --uavs) uavs=${2:?}; shift 2 ;;
        --physics) physics=${2:?}; shift 2 ;;
        --no-mpc) mpc=0; shift ;;
        *) usage ;;
      esac
    done
    [[ $net =~ ^(ideal|field|degraded)$ && $cpu =~ ^(on|off)$ && $uavs =~ ^[13]$
       && $physics =~ ^(gazebo|sitl)$ ]] || usage
    bash "$here/tools/make_x86_lock.sh" --check >/dev/null
    export SIM_UAVS=$uavs SIM_PHYSICS=$physics SIM_MPC=$mpc SIM_GUI=$gui NET_PROFILE=$net
    # One UAV flies the centre lane: solo1 spawns at (0, 0) (sim/config/sim_field_1.yaml).
    [[ $uavs == 1 ]] && export SOLO1_START=0,0
    export GZ_TARGET=sitl GZ_RUNTIME=runc
    [[ $physics == gazebo ]] && GZ_TARGET=gz GZ_RUNTIME=nvidia
    export SOLO1_CPU_QUOTA=0 SOLO2_CPU_QUOTA=0 SOLO3_CPU_QUOTA=0
    if [[ $cpu == on ]]; then
      export SOLO1_CPU_QUOTA=$PI4_CPU_QUOTA SOLO2_CPU_QUOTA=$PI5_CPU_QUOTA SOLO3_CPU_QUOTA=$PI5_CPU_QUOTA
    fi
    if ((gui)); then
      command -v xhost >/dev/null && xhost +local:docker >/dev/null || true
    fi
    mkdir -p "$repo/runs/sim"
    compose --profile gui down --remove-orphans >/dev/null 2>&1 || true
    compose up -d $(services "$uavs")
    # RViz (laptop.rviz) shares the gcs network/IPC namespace, like the laptop in the field.
    ((gui)) && compose --profile gui up -d rviz
    printf 'UAVS=%s\nPHYSICS=%s\nNET=%s\nCPU=%s\nMPC=%s\nGUI=%s\n' \
      "$uavs" "$physics" "$net" "$cpu" "$mpc" "$gui" > "$state"
    if ((uavs > 1)); then
      # Laptop role: the shared origin is latched on the ground, before any arming.
      compose exec -d gcs bash -c "source /ros2_ws/install/setup.bash && exec ros2 run \
        solo_mpc_hardware swarm_origin --fleet /sim/config/sim_fleet.yaml \
        --scenario /sim/config/sim_field.yaml --settings /sim/config/sim_settings.yaml \
        > /ros2_ws/runs/swarm_origin.log 2>&1"
    fi
    echo "up: $uavs UAV(s), physics=$physics, net=$net, cpu=$cpu, mpc=$mpc, gui=$gui"
    echo "next: bash sim/run.sh scenario   (or: status, commander, down)"
    ;;

  scenario)
    [[ -f $state ]] || { echo "run 'sim/run.sh up' first" >&2; exit 1; }
    source "$state"
    bag=0 rest=()
    for a in "$@"; do [[ $a == --bag ]] && bag=1 || rest+=("$a"); done
    if ((bag)); then
      # Rosbag (sqlite .db3) of the run for RViz/Foxglove replay on another machine:
      # runs/sim/gcs/bags/sim_<date>_<net>_<cpu>/ (sim/README.md "Ghi bag").
      # The recorder is one more DDS participant: under field/degraded it adds packets
      # through netem (the loss model assumes PKT_RATE), so keep it out of matrix cells.
      name="sim_$(date +%Y%m%d_%H%M%S)_${NET}_${CPU}"
      topics="/tf /tf_static /sim/obstacles /target/ground_truth /swarm/mission_cmd /swarm/origin"
      for ((i = 1; i <= UAVS; i++)); do
        topics+=" /solo$i/scan /solo$i/mode /solo$i/armed /solo$i/rel_alt /solo$i/link_ok"
        topics+=" /sim/solo$i/ground_truth /sim/solo$i/gt_pose /sim/solo$i/gt_path"
        for t in pose velocity path prediction corridor trajectory status link_status shared_plan; do
          topics+=" /uav$i/mpc/$t"
        done
      done
      ((UAVS == 1)) && topics+=" /mpc/status /mpc/link_status"
      compose exec -d gcs bash -c "source /ros2_ws/install/setup.bash && exec python3 \
        /sim/scenario/viz_helper.py --uavs $UAVS > /ros2_ws/runs/viz_helper.log 2>&1"
      compose exec -d gcs bash -c "source /ros2_ws/install/setup.bash && mkdir -p /ros2_ws/runs/bags \
        && exec ros2 bag record -o /ros2_ws/runs/bags/$name $topics > /ros2_ws/runs/bag_record.log 2>&1"
      stop_bag() {
        # SIGINT so the recorder writes metadata.yaml; wait for it before anything else.
        compose exec -T gcs bash -c "pkill -INT -f 'ros2 bag record'; \
          for _ in \$(seq 20); do pgrep -f 'ros2 bag record' >/dev/null || break; sleep 0.5; done; \
          pkill -INT -f viz_helper.py; chown -R $(id -u):$(id -g) /ros2_ws/runs/bags/$name" || true
        echo "bag: runs/sim/gcs/bags/$name"
      }
      trap stop_bag EXIT
      sleep 3   # recorder subscribed before the scenario starts
    fi
    compose exec gcs bash -c "source /ros2_ws/install/setup.bash && \
      python3 /sim/scenario/line_avoid.py --uavs $UAVS --gz-ip $GZ_IP --net $NET --cpu $CPU \
      --min-rtf $SIM_MIN_RTF ${rest[*]:-}"
    ;;

  check)
    [[ -f $state ]] || { echo "run 'sim/run.sh up' first" >&2; exit 1; }
    compose exec -w /sim/scenario gcs bash -c "source /ros2_ws/install/setup.bash && \
      python3 /sim/scenario/mavlink_check.py --gz-ip $GZ_IP $*"
    ;;

  commander)
    compose exec gcs bash -c "source /ros2_ws/install/setup.bash && exec ros2 run solo_bridge \
      swarm_commander --fleet /sim/config/sim_fleet.yaml --scenario /sim/config/sim_field.yaml \
      --settings /sim/config/sim_settings.yaml"
    ;;

  status)
    compose ps
    [[ -f $state ]] || exit 0
    cat "$state"; source "$state"
    compose exec gcs bash -c "source /ros2_ws/install/setup.bash && \
      python3 /sim/scenario/status.py --uavs $UAVS" || true
    ;;

  down)
    compose --profile gui down --remove-orphans
    rm -f "$state"
    ;;

  *) usage ;;
esac
