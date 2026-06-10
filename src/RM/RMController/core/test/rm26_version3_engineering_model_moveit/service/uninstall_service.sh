#!/usr/bin/env bash

set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo --preserve-env=PATH bash "$0" "$@"
fi

SERVICE_NAME="rm26_engineering_robor_control.service"
TARGET_SERVICE="/etc/systemd/system/${SERVICE_NAME}"

if systemctl list-unit-files "${SERVICE_NAME}" --no-legend | grep -q "^${SERVICE_NAME}"; then
  systemctl stop "${SERVICE_NAME}" || true
  systemctl disable "${SERVICE_NAME}" || true
fi

rm -f "${TARGET_SERVICE}"
systemctl daemon-reload

echo "Uninstalled ${SERVICE_NAME}"
