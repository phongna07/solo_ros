#!/bin/bash
# Print a Fast DDS discovery profile.
# When ROS_PEERS is set: pure Unicast (peers + 127.0.0.1, no 239.255.0.1 multicast)
# so Wi-Fi routers do not throttle/drop multicast PDP traffic.
# When ROS_PEERS is empty: default LAN multicast (239.255.0.1) + 127.0.0.1.
# Usage: fastdds_profile.sh "192.168.2.100,192.168.2.101,192.168.2.102,192.168.2.103" > fastdds_peers.xml
# Used by the container entrypoint (from $ROS_PEERS) and on the laptop by hand.
#
# FASTDDS_PEERS_RANGE (default 32): ports probed per initial peer, i.e. how many participants
# (ROS processes) per machine discovery reaches. Fast DDS 2.6 defaults to 4, which left
# 16 of 64 inter-Pi process pairs disconnected with 8 processes per Pi
# (docs/audit_2026-12-12.md, section 2). The range is a UDPv4 transport setting, so the
# profile declares its own UDPv4 + SHM transports (the same pair Fast DDS builds in).
set -euo pipefail

peers="${1:-}"
range="${FASTDDS_PEERS_RANGE:-32}"
if ! [[ "$range" =~ ^[1-9][0-9]{0,2}$ ]]; then
  echo "fastdds_profile.sh: FASTDDS_PEERS_RANGE='$range' is not an integer in 1..999" >&2
  exit 1
fi
locators=""
IFS=',' read -ra list <<< "$peers"
for ip in "${list[@]}"; do
  ip="$(echo "$ip" | tr -d '[:space:]')"
  [ -z "$ip" ] && continue
  if ! [[ "$ip" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
    echo "fastdds_profile.sh: '$ip' is not an IPv4 address" >&2
    exit 1
  fi
  locators+="          <locator><udpv4><address>${ip}</address></udpv4></locator>"$'\n'
done

multicast=""
if [ -z "$locators" ]; then
  multicast="          <locator><udpv4><address>239.255.0.1</address></udpv4></locator>"$'\n'
fi

cat <<XML
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profile">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>solo_udpv4</transport_id>
      <type>UDPv4</type>
      <maxInitialPeersRange>${range}</maxInitialPeersRange>
    </transport_descriptor>
    <transport_descriptor>
      <transport_id>solo_shm</transport_id>
      <type>SHM</type>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="solo_discovery" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>solo_udpv4</transport_id>
        <transport_id>solo_shm</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
      <builtin>
        <initialPeersList>
          <!-- processes on this host (and LAN multicast only when ROS_PEERS is empty) -->
${multicast}          <locator><udpv4><address>127.0.0.1</address></udpv4></locator>
          <!-- unicast peers from ROS_PEERS -->
${locators}        </initialPeersList>
      </builtin>
    </rtps>
  </participant>
</profiles>
XML
