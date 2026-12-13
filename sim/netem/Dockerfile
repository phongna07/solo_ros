# netem sidecar: shares the network namespace of one "Pi" (network_mode: service:<name>) and
# delays/drops only its DDS traffic to the other Pis and the laptop (sim/netem/apply.sh).
# ping: RTT check between the sidecars (both egress directions are delayed).
FROM ubuntu:22.04
RUN apt-get update && apt-get install -y --no-install-recommends iproute2 iputils-ping \
    && rm -rf /var/lib/apt/lists/*
CMD ["/sim/netem/apply.sh"]
