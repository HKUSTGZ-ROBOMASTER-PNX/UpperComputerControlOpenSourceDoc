#!/usr/bin/env bash
#
# ECAT2CAN Service Uninstallation Script
# This script removes the ECAT2CAN systemd service
#
# Usage: sudo ./uninstall.sh
#

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
BLUE='\033[0;34m'
NC='\033[0m' # No Color

# Check if running as root
if [[ $EUID -ne 0 ]]; then
   echo -e "${RED}Error: This script must be run as root (use sudo)${NC}"
   exit 1
fi

# Service and launch script file names
SERVICE_FILE="ecat2can.service"
LAUNCH_SCRIPT="ecat2can.launch.sh"
SERVICE_DIR="/etc/systemd/system"
BIN_DIR="/usr/local/bin"
ENV_FILE="/etc/default/ecat2can"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo -e "${YELLOW}========================================"
echo -e "ECAT2CAN Service Uninstallation"
echo -e "========================================${NC}"
echo ""

# Check if service is installed
if ! systemctl list-unit-files "${SERVICE_FILE}" 2>/dev/null | grep -q "${SERVICE_FILE}"; then
    echo -e "${BLUE}[*] Service ${SERVICE_FILE} is not installed, skipping uninstall${NC}"
    exit 0
fi

# Ask for confirmation
echo -e "${YELLOW}[!] Warning: This will uninstall the ECAT2CAN service${NC}"
echo -e "${YELLOW}[!] The following will be removed:${NC}"
echo "    - Systemd service: ${SERVICE_DIR}/${SERVICE_FILE}"
echo "    - Launch script: ${BIN_DIR}/${LAUNCH_SCRIPT}"
echo "    - Environment file: ${ENV_FILE}"
echo ""
echo -e "${YELLOW}[?] Are you sure you want to continue? (yes/no)${NC}"
read -r -p "Enter your choice: " CONFIRM

if [[ ! "$CONFIRM" =~ ^[Yy][Ee][Ss]$ ]]; then
    echo -e "${BLUE}Uninstall cancelled${NC}"
    exit 0
fi

echo ""
echo -e "${YELLOW}[*] Starting ECAT2CAN service uninstallation...${NC}"

# 1. Stop the service
echo -e "${YELLOW}[*] Stopping ECAT2CAN service...${NC}"
if systemctl is-active --quiet "${SERVICE_FILE}"; then
    systemctl stop "${SERVICE_FILE}"
    echo -e "${GREEN}[✓] Service stopped${NC}"
else
    echo -e "${BLUE}[*] Service is not running${NC}"
fi

# 2. Disable the service
echo -e "${YELLOW}[*] Disabling ECAT2CAN service...${NC}"
systemctl disable "${SERVICE_FILE}"
echo -e "${GREEN}[✓] Service disabled${NC}"

# 3. Remove the service file
echo -e "${YELLOW}[*] Removing systemd service file...${NC}"
if [ -f "${SERVICE_DIR}/${SERVICE_FILE}" ]; then
    rm -f "${SERVICE_DIR}/${SERVICE_FILE}"
    echo -e "${GREEN}[✓] Service file removed${NC}"
else
    echo -e "${BLUE}[*] Service file not found${NC}"
fi

# 4. Remove the launch script
echo -e "${YELLOW}[*] Removing launch script...${NC}"
if [ -f "${BIN_DIR}/${LAUNCH_SCRIPT}" ]; then
    rm -f "${BIN_DIR}/${LAUNCH_SCRIPT}"
    echo -e "${GREEN}[✓] Launch script removed${NC}"
else
    echo -e "${BLUE}[*] Launch script not found${NC}"
fi

# 5. Reload systemd daemon
echo -e "${YELLOW}[*] Reloading systemd daemon...${NC}"
systemctl daemon-reload
echo -e "${GREEN}[✓] Systemd daemon reloaded${NC}"

# 6. Optional: Remove log directory
echo ""
echo -e "${YELLOW}[?] Do you want to remove the logs directory? (yes/no)${NC}"
read -r -p "Enter your choice: " REMOVE_LOGS

if [[ "$REMOVE_LOGS" =~ ^[Yy][Ee][Ss]$ ]]; then
    if [ -f "${ENV_FILE}" ]; then
        # shellcheck disable=SC1090
        source "${ENV_FILE}"
    fi
    LOG_DIR="${ECAT2CAN_LOG_DIR:-}"
    if [ -d "${LOG_DIR}" ]; then
        echo -e "${YELLOW}[*] Removing logs directory: ${LOG_DIR}${NC}"
        rm -rf "${LOG_DIR}"
        echo -e "${GREEN}[✓] Logs directory removed${NC}"
    else
        echo -e "${BLUE}[*] Logs directory not configured or not found${NC}"
    fi
fi

# 7. Remove the environment file
echo -e "${YELLOW}[*] Removing environment file...${NC}"
if [ -f "${ENV_FILE}" ]; then
    rm -f "${ENV_FILE}"
    echo -e "${GREEN}[✓] Environment file removed${NC}"
else
    echo -e "${BLUE}[*] Environment file not found${NC}"
fi

echo ""
echo -e "${GREEN}========================================"
echo -e "Uninstallation completed successfully!"
echo -e "========================================${NC}"
echo ""
echo -e "${YELLOW}Summary:${NC}"
echo "  - Service file removed from: ${SERVICE_DIR}/${SERVICE_FILE}"
echo "  - Launch script removed from: ${BIN_DIR}/${LAUNCH_SCRIPT}"
echo "  - Environment file removed from: ${ENV_FILE}"
echo "  - Service is no longer enabled or running"
echo ""
echo -e "${YELLOW}To reinstall the service later, run:${NC}"
echo "  sudo ${SCRIPT_DIR}/install.sh"
echo ""
