#!/bin/bash
# Phase 4 matrix: line_avoid with 3 UAVs for every network profile x CPU limit (docs/sim_plan.md).
#   bash sim/tools/matrix.sh [--nets "ideal field degraded"] [--cpus "off on"] [--repeat N]
# Each cell: run.sh up (fresh containers) + run.sh scenario. Runs with RTF < 0.95 are INVALID.
# Table: runs/sim/matrix_<date>.md, full log of every cell: runs/sim/matrix_<date>/<net>_<cpu>_<k>.log
# (summaries: runs/sim/gcs/scenario/*.json).
set -uo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
repo="$(cd "$here/.." && pwd)"
nets="ideal field degraded" cpus="off on" repeat=1
while (($#)); do
  case "$1" in
    --nets) nets=$2; shift 2 ;;
    --cpus) cpus=$2; shift 2 ;;
    --repeat) repeat=$2; shift 2 ;;
    *) sed -n '2,5p' "$0"; exit 2 ;;
  esac
done
stamp=$(date +%Y%m%d_%H%M%S)
out="$repo/runs/sim/matrix_$stamp.md" logs="$repo/runs/sim/matrix_$stamp"
mkdir -p "$logs"
files=()
for net in $nets; do
  for cpu in $cpus; do
    for ((k = 1; k <= repeat; k++)); do
      echo "== net=$net cpu=$cpu run $k"
      log="$logs/${net}_${cpu}_$k.log"
      bash "$here/run.sh" up --uavs 3 --net "$net" --cpu "$cpu" > "$log" 2>&1 || { echo "up failed (see $log)"; continue; }
      # No `run.sh status` between up and scenario: with it, 24/24 cells failed in setup
      # (link lost / GUIDED skipped), without it 2/2 flew (2026-12-13, cause unknown).
      bash "$here/run.sh" scenario 2>&1 | tee -a "$log" | grep -E '^RESULT|^summary'
      f=$(sed -n 's|^summary: runs/sim/gcs/scenario/||p' "$log")
      [[ -n $f ]] && files+=("$repo/runs/sim/gcs/scenario/$f")
    done
  done
done
bash "$here/run.sh" down >/dev/null 2>&1
python3 - "$out" "${files[@]}" <<'PY'
import json, sys
out, files = sys.argv[1], sys.argv[2:]
rows = ["| net | cpu | result | arrival sim s (solo1/2/3) | min UAV dist m | min pillar m | stop/failed cycles | RTF | failures |",
        "|---|---|---|---|---|---|---|---|---|"]
for f in files:
    s = json.load(open(f))
    names = ("solo1", "solo2", "solo3")
    arr = "/".join(str(s.get("arrival_s", {}).get(n, "-")) for n in names)
    cyc = "/".join(f'{s.get("stop_branch_cycles", {}).get(n, "-")},{s.get("failed_cycles", {}).get(n, "-")}' for n in names)
    rows.append(f'| {s["net"]} | {s["cpu"]} | {s["result"]} | {arr} | {s.get("min_uav_distance_m")} '
                f'| {s.get("min_pillar_clearance_m")} | {cyc} | {s.get("rtf")} | {"; ".join(s.get("failures", []))} |')
open(out, "w").write("\n".join(rows) + "\n")
print("\n".join(rows)); print(f"table: {out}")
PY
