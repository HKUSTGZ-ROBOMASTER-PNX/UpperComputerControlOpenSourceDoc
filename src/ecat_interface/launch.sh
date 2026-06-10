#!/usr/bin/env bash

set -e

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP_PATH="/opt/ros/${ROS_DISTRO}/setup.bash"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -z "${ECAT2CAN_INSTALL_DIR:-}" ]; then
    for candidate in \
        "${SCRIPT_DIR}/install" \
        "${SCRIPT_DIR}/../../install"
    do
        if [ -f "${candidate}/setup.bash" ]; then
            ECAT2CAN_INSTALL_DIR="$(cd "${candidate}" && pwd)"
            break
        fi
    done
fi

if [ -z "${ECAT2CAN_INSTALL_DIR:-}" ]; then
    echo "ECAT2CAN_INSTALL_DIR is not set and no install/setup.bash was found nearby" >&2
    exit 1
fi

source "${ROS_SETUP_PATH}"
source "${ECAT2CAN_INSTALL_DIR}/setup.bash"

exec ros2 launch rm_ecat2can launch.py
