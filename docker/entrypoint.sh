#!/bin/bash
# Source ROS 2 and the MOCHA workspace, then run the given command.
set -e
# shellcheck disable=SC1090
. "/opt/ros/${ROS_DISTRO}/setup.bash"
# shellcheck disable=SC1091
. /ws/install/setup.bash
exec "$@"
