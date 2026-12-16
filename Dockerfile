# MOCHA (Multi-robot Opportunistic Communication for Heterogeneous Collaboration)
# ROS 2 Humble workspace with mocha_core, mocha_launch and interface_rajant.
#
# Build:   docker build -t osrr/kumarrobotics__mocha:demo .
#
# Default run: build-time workspace + upstream unit tests (colcon test: database,
# ZMQ comm node, synchronization channel state machine, database server,
# translator, topic publisher) and a summary line "[demo] RESULT: PASS|FAIL":
#          docker run --rm --network none -e ROS_DOMAIN_ID=16 osrr/kumarrobotics__mocha:demo
#
# Multi-robot demo (3 robots, each in its own container, linked by a private
# internal Docker network that stands in for the mesh radios; RSSI messages
# are emulated, and one robot is physically disconnected for a while):
#          docker/run_multirobot_demo.sh osrr/kumarrobotics__mocha:demo [log dir]
#          (3 containers with --cpus=1 each; creates/removes network mocha_demo_net)
#
# One robot by hand (inside a container, with configs from docker/config):
#          docker run --rm -it osrr/kumarrobotics__mocha:demo ros2 launch mocha_core \
#              database_translators_publishers.launch.py robot_name:=basestation \
#              robot_configs:=/ws/src/MOCHA/docker/config/robot_configs.yaml \
#              topic_configs:=/ws/src/MOCHA/docker/config/topic_configs.yaml \
#              radio_configs:=/ws/src/MOCHA/docker/config/radio_configs.yaml
#
# The Rajant radio interface (interface_rajant) is built but not used: it needs
# a proprietary BreadCrumb API jar and real radios.

ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions python3-colorama python3-zmq \
        python3-lz4 python3-pytest python3-yaml iputils-ping \
        ros-${ROS_DISTRO}-smach ros-${ROS_DISTRO}-vision-msgs \
        ros-${ROS_DISTRO}-nav-msgs ros-${ROS_DISTRO}-sensor-msgs \
        ros-${ROS_DISTRO}-geometry-msgs ros-${ROS_DISTRO}-ament-cmake-pytest \
        ros-${ROS_DISTRO}-rosidl-default-generators \
        ros-${ROS_DISTRO}-ros2launch \
    && rm -rf /var/lib/apt/lists/*

RUN useradd -m -u 1000 mocha && mkdir -p /ws/src && chown -R mocha:mocha /ws
COPY --chown=mocha:mocha . /ws/src/MOCHA
USER mocha
WORKDIR /ws

RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --parallel-workers 3 --event-handlers console_direct+

ENV ROS_DISTRO=${ROS_DISTRO}
ENTRYPOINT ["/ws/src/MOCHA/docker/entrypoint.sh"]
CMD ["/ws/src/MOCHA/docker/run_tests.sh"]
