# Simulation-only image (never deployed to a Pi). Build context: the repository root.
#   target sitl: ArduCopter 4.5.3 SITL on ROS 2 Humble (Phase 1, SITL's own physics)
#   target gz:   + Gazebo Harmonic, ros_gz (Humble <-> Harmonic) and ardupilot_gazebo (Phase 2+)
# Same distro (jammy / Humble) and DDS (Fast DDS 2.6) as the Pi image `solo`.

# ---------------------------------------------------------------- ArduCopter SITL
FROM ros:humble-ros-base-jammy AS ardupilot-builder
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential ccache g++ git pkg-config python3-dev python3-pip python3-setuptools \
    && rm -rf /var/lib/apt/lists/*
# Build-time Python modules of ArduPilot's waf (mavgen, DroneCAN DSDL, empy templates).
RUN pip3 install --no-cache-dir empy==3.3.4 future==1.0.0 lxml==5.3.0 pexpect==4.9.0 \
      dronecan==1.0.26 pyserial==3.5
# Same firmware as the three real Solos.
ARG ARDUPILOT_TAG=Copter-4.5.3
WORKDIR /ardupilot
RUN git clone --depth 1 --branch ${ARDUPILOT_TAG} --recurse-submodules --shallow-submodules \
      https://github.com/ArduPilot/ardupilot.git . \
 && ./waf configure --board sitl \
 && ./waf copter \
 && ./build/sitl/bin/arducopter --help | head -3

FROM ros:humble-ros-base-jammy AS sitl
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      iproute2 python3-pip procps \
    && rm -rf /var/lib/apt/lists/* \
 && pip3 install --no-cache-dir pymavlink==2.4.50
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
COPY --chmod=755 docker/fastdds_profile.sh /usr/local/bin/fastdds_profile.sh
COPY --from=ardupilot-builder /ardupilot/build/sitl/bin/arducopter /opt/ardupilot/bin/arducopter
COPY --from=ardupilot-builder /ardupilot/Tools/autotest/default_params/copter.parm \
     /ardupilot/Tools/autotest/default_params/gazebo-iris.parm /opt/ardupilot/params/
ENV PATH=/opt/ardupilot/bin:$PATH
RUN arducopter --help >/dev/null
ENTRYPOINT ["/entrypoint.sh"]
CMD ["/sim/gz/start.sh"]

# ---------------------------------------------------------------- Gazebo Harmonic
FROM sitl AS gz
RUN apt-get update && apt-get install -y --no-install-recommends curl git gnupg lsb-release \
 && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
      -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
      > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      gz-harmonic ros-humble-ros-gzharmonic \
      build-essential cmake libgz-sim8-dev rapidjson-dev libopencv-dev \
      libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    && rm -rf /var/lib/apt/lists/*
# ArduPilotPlugin (JSON lock-step interface) and the Iris model it drives.
ARG ARDUPILOT_GAZEBO_COMMIT=9a6e3a05543112e12bf7045a892e4e29c1711e16
RUN git clone https://github.com/ArduPilot/ardupilot_gazebo.git /opt/ardupilot_gazebo \
 && cd /opt/ardupilot_gazebo && git checkout ${ARDUPILOT_GAZEBO_COMMIT} \
 && GZ_VERSION=harmonic cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo \
 && cmake --build build -j"$(nproc)" \
 && rm -rf .git
ENV GZ_VERSION=harmonic \
    GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ardupilot_gazebo/build \
    GZ_SIM_RESOURCE_PATH=/sim/gz/models:/opt/ardupilot_gazebo/models:/opt/ardupilot_gazebo/worlds
