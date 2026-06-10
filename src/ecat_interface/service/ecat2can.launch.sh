#!/usr/bin/env bash

# ECAT2CAN Launch Script for systemd
# This script sets up the ROS 2 environment and launches the rm_ecat2can application

# Configuration (adjust these paths as needed)
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
WORKSPACE_INSTALL="/home/pnx/code/soem_interface/install"
ROS_SETUP_PATH="/opt/ros/${ROS_DISTRO}/setup.bash"

# Log directory and file setup
LOG_DIR="${WORKSPACE_INSTALL}/logs"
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