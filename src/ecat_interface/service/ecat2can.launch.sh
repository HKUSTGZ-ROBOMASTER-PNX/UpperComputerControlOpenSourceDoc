#!/usr/bin/env bash

# ECAT2CAN Launch Script for systemd
# This script sets up the ROS 2 environment and launches the rm_ecat2can application

# Configuration
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_SETUP_PATH="/opt/ros/${ROS_DISTRO}/setup.bash"

if [ -z "${ECAT2CAN_INSTALL_DIR:-}" ]; then
    SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    for candidate in \
        "${SCRIPT_DIR}/../install" \
        "${SCRIPT_DIR}/../../install" \
        "${SCRIPT_DIR}/../../../install"
    do
        if [ -f "${candidate}/setup.bash" ]; then
            ECAT2CAN_INSTALL_DIR="$(cd "${candidate}" && pwd)"
            break
        fi
    done
fi

if [ -z "${ECAT2CAN_INSTALL_DIR:-}" ]; then
    echo "[ERROR] ECAT2CAN_INSTALL_DIR is not set and no install/setup.bash was found nearby" >&2
    exit 1
fi

WORKSPACE_INSTALL="${ECAT2CAN_INSTALL_DIR}"

# Log directory and file setup
LOG_DIR="${ECAT2CAN_LOG_DIR:-${WORKSPACE_INSTALL}/logs}"
TIMESTAMP=$(date +"%Y-%m-%d_%H-%M-%S")
LOG_FILE="${LOG_DIR}/ecat2can_${TIMESTAMP}.log"

# Create logs directory if it doesn't exist
mkdir -p "${LOG_DIR}"

# Redirect all output (stdout and stderr) to log file and console simultaneously
exec 1> >(tee -a "${LOG_FILE}")
exec 2> >(tee -a "${LOG_FILE}" >&2)

# Log startup
echo "========================================"
echo "Starting ECAT2CAN service at $(date)"
echo "========================================"
echo "Log file: ${LOG_FILE}"
echo "Process ID: $$"
echo ""

# Verify ROS 2 is installed
if [ ! -f "${ROS_SETUP_PATH}" ]; then
    echo "[ERROR] ROS 2 setup file not found at ${ROS_SETUP_PATH}" >&2
    exit 1
fi

# Verify workspace is installed
if [ ! -f "${WORKSPACE_INSTALL}/setup.bash" ]; then
    echo "[ERROR] Workspace setup file not found at ${WORKSPACE_INSTALL}/setup.bash" >&2
    exit 1
fi

# Source ROS 2 and workspace environments
echo "[INFO] Sourcing ROS 2 environment from: ${ROS_SETUP_PATH}"
source "${ROS_SETUP_PATH}"

echo "[INFO] Sourcing workspace from: ${WORKSPACE_INSTALL}/setup.bash"
source "${WORKSPACE_INSTALL}/setup.bash"

# Launch the rm_ecat2can application
echo ""
echo "[INFO] Launching rm_ecat2can..."
echo "========================================"
exec ros2 launch rm_ecat2can launch.py
