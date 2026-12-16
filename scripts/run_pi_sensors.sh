#!/usr/bin/env bash
set -eo pipefail

ROOT_DIR="${TENNIS_ROBOT_ROOT:-/home/thanos/tennis-robot}"
source /opt/ros/jazzy/setup.bash
source "$ROOT_DIR/ros2_ws/install_jazzy/setup.bash"
export TENNIS_ROBOT_ROOT="$ROOT_DIR"
# Do not depend on login-scoped POSIX shared memory: logind RemoveIPC can
# remove a non-root service user's Fast DDS objects after SSH logout.
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
exec ros2 launch tennis_robot real_sensors.launch.py start_sensor_snapshot:=true
