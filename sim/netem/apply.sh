#!/bin/sh
# Wi-Fi model for one "Pi" container: netem on eth0 egress, only for packets to the DDS peers
# (laptop .100 and the Pis .101-.103). MAVLink and LiDAR from the gz container (.200) stay
# undelayed, as the UART and the local LD19 on a real Pi. Each direction of a link is delayed
# once, at its sender.
#   apply.sh [profile]          profile: sim/netem/profiles/<name> (default $NET_PROFILE)
#   env SELF_IP, DDS_PEERS ("ip ip ..."), PKT_RATE; KEEP=0 exits after applying (default: stays up).
# Check: docker exec <sidecar> tc -s qdisc show dev eth0  (netem 40: counters grow with DDS).
set -eu
dev=eth0
profile=${1:-${NET_PROFILE:-ideal}}
file=/sim/netem/profiles/$profile
[ -f "$file" ] || { echo "netem: unknown profile $profile" >&2; exit 2; }
NETEM="" DELAY="" LOSS_PCT="" GAP_S=""
. "$file"
# Time-based profiles (DELAY, LOSS_PCT, GAP_S) -> netem arguments. Gilbert-Elliott loss counts
# packets, so the burst length in time depends on this sender's packet rate (PKT_RATE, packets/s
# to the DDS peers, from .env.sim): mean burst = GAP_S * PKT_RATE packets, all lost (1-h 100 %);
# r = 1/burst, p = r * loss / (1 - loss) -> LOSS_PCT % lost, one gap every GAP_S / loss seconds.
if [ -z "$NETEM" ] && { [ -n "$DELAY" ] || [ -n "$LOSS_PCT" ]; }; then
  [ -n "$DELAY" ] && NETEM="delay $DELAY"
  if [ -n "$LOSS_PCT" ]; then
    ge=$(awk -v l="$LOSS_PCT" -v g="${GAP_S:?}" -v n="${PKT_RATE:?}" 'BEGIN {
      r = 100 / (g * n); p = r * l / (100 - l); printf "%.6f%% %.6f%%", p, r }')
    NETEM="$NETEM loss gemodel $ge 100% 0%"
  fi
fi
tc qdisc del dev "$dev" root 2>/dev/null || true
if [ -n "$NETEM" ]; then
  # Bands 1-3 keep the default priomap; band 4 (netem) gets only the filtered destinations.
  tc qdisc add dev "$dev" root handle 1: prio bands 4 priomap 1 2 2 2 1 2 0 0 1 1 1 1 1 1 1 1
  # shellcheck disable=SC2086
  tc qdisc add dev "$dev" parent 1:4 handle 40: netem $NETEM
  for ip in ${DDS_PEERS:?}; do
    [ "$ip" = "${SELF_IP:?}" ] && continue
    tc filter add dev "$dev" parent 1: protocol ip prio 1 u32 match ip dst "$ip/32" flowid 1:4
  done
fi
echo "netem $profile on $SELF_IP (PKT_RATE ${PKT_RATE:-?}): ${NETEM:-none}"
tc qdisc show dev "$dev"
[ "${KEEP:-1}" = 1 ] && exec sleep infinity
