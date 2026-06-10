#!/usr/bin/env bash
# 
# ECAT2CAN Service Installation Script
# This script installs and activates the ECAT2CAN systemd service
#
# Usage: sudo ./install.sh
#

set -e

# Colors for output
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m' # No Color

# Check if running as root
if [[ $EUID -ne 0 ]]; then
   echo -e "${RED}Error: This script must be run as root (use sudo)${NC}"
   exit 1
fi

# Get the directory where this script is located
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVICE_DIR="/etc/systemd/system"
BIN_DIR="/usr/local/bin"
ENV_FILE="/etc/default/ecat2can"

# Service and launch script file names
SERVICE_FILE="ecat2can.service"
LAUNCH_SCRIPT="ecat2can.launch.sh"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
WORKSPACE_INSTALL="${ECAT2CAN_INSTALL_DIR:-${WORKSPACE_ROOT}/install}"
LOG_DIR="${ECAT2CAN_LOG_DIR:-${WORKSPACE_INSTALL}/logs}"

echo -e "${YELLOW}[*] Installing ECAT2CAN systemd service...${NC}"

# 1. Install the launch script
echo -e "${YELLOW}[*] Installing launch script to ${BIN_DIR}/${LAUNCH_SCRIPT}${NC}"
cp "${SCRIPT_DIR}/${LAUNCH_SCRIPT}" "${BIN_DIR}/${LAUNCH_SCRIPT}"

# Make it executable
chmod +x "${BIN_DIR}/${LAUNCH_SCRIPT}"
echo -e "${GREEN}[✓] Launch script installed and made executable${NC}"

# 2. Install the environment file
echo -e "${YELLOW}[*] Writing environment file to ${ENV_FILE}${NC}"
cat > "${ENV_FILE}" <<EOF
ECAT2CAN_INSTALL_DIR=${WORKSPACE_INSTALL}
ECAT2CAN_LOG_DIR=${LOG_DIR}
EOF
chmod 644 "${ENV_FILE}"
echo -e "${GREEN}[✓] Environment file installed${NC}"

# 3. Install the systemd service file
echo -e "${YELLOW}[*] Installing systemd service to ${SERVICE_DIR}/${SERVICE_FILE}${NC}"
cp "${SCRIPT_DIR}/${SERVICE_FILE}" "${SERVICE_DIR}/${SERVICE_FILE}"

# Set proper permissions on service file
chmod 644 "${SERVICE_DIR}/${SERVICE_FILE}"
echo -e "${GREEN}[✓] Service file installed with correct permissions${NC}"

# 4. Reload systemd daemon to recognize the new service
echo -e "${YELLOW}[*] Reloading systemd daemon...${NC}"
systemctl daemon-reload
echo -e "${GREEN}[✓] Systemd daemon reloaded${NC}"

# 5. Enable the service (will start on boot)
echo -e "${YELLOW}[*] Enabling ECAT2CAN service to start on boot...${NC}"
systemctl enable "${SERVICE_FILE}"
echo -e "${GREEN}[✓] Service enabled${NC}"

# 6. Start the service immediately
echo -e "${YELLOW}[*] Starting ECAT2CAN service...${NC}"
systemctl start "${SERVICE_FILE}"

# Check if service started successfully
if systemctl is-active --quiet "${SERVICE_FILE}"; then
    echo -e "${GREEN}[✓] Service started successfully${NC}"
else
    echo -e "${RED}[✗] Service failed to start. Check logs with: sudo journalctl -u ${SERVICE_FILE} -n 50${NC}"
    exit 1
fi

# 7. Print service status
echo ""
echo -e "${YELLOW}[*] Service Status:${NC}"
systemctl status "${SERVICE_FILE}" --no-pager

# 8. Print useful commands
echo ""
echo -e "${GREEN}Installation completed successfully!${NC}"
echo ""
echo -e "${YELLOW}Useful commands:${NC}"
echo "  View service status:        sudo systemctl status ecat2can.service"
echo "  View service logs:          sudo journalctl -u ecat2can.service -n 100"
echo "  View live logs:             sudo journalctl -u ecat2can.service -f"
echo "  Restart service:            sudo systemctl restart ecat2can.service"
echo "  Stop service:               sudo systemctl stop ecat2can.service"
echo "  Start service:              sudo systemctl start ecat2can.service"
echo "  Disable auto-start on boot: sudo systemctl disable ecat2can.service"
echo "  Uninstall service:          sudo systemctl disable ecat2can.service && sudo rm /etc/systemd/system/ecat2can.service && sudo rm /usr/local/bin/ecat2can.launch.sh && sudo systemctl daemon-reload"
echo ""
