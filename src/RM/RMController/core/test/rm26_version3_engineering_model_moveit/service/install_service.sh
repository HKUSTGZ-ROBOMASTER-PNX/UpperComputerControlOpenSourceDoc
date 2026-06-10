#!/usr/bin/env bash

set -euo pipefail

if [[ "${EUID}" -ne 0 ]]; then
  exec sudo --preserve-env=PATH bash "$0" "$@"
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVICE_TEMPLATE="${SCRIPT_DIR}/rm26_engineering_robor_control.service"
SERVICE_NAME="$(basename "${SERVICE_TEMPLATE}")"
TARGET_SERVICE="/etc/systemd/system/${SERVICE_NAME}"

if git -C "${SCRIPT_DIR}" rev-parse --show-toplevel >/dev/null 2>&1; then
  WORKSPACE_ROOT="$(git -C "${SCRIPT_DIR}" rev-parse --show-toplevel)"
else
  WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../../../.." && pwd)"
fi

RUN_USER="${SUDO_USER:-${USER}}"
RUN_HOME="$(getent passwd "${RUN_USER}" | cut -d: -f6)"
RUN_GROUP="$(id -gn "${RUN_USER}")"

if [[ -z "${RUN_HOME}" ]]; then
  echo "Cannot determine home directory for user: ${RUN_USER}" >&2
  exit 1
fi

if [[ ! -f "${WORKSPACE_ROOT}/source.bash" ]]; then
  echo "Missing file: ${WORKSPACE_ROOT}/source.bash" >&2
  exit 1
fi

TMP_FILE="$(mktemp)"
trap 'rm -f "${TMP_FILE}"' EXIT

sed \
  -e "s|__USER__|${RUN_USER}|g" \
  -e "s|__GROUP__|${RUN_GROUP}|g" \
  -e "s|__HOME__|${RUN_HOME}|g" \
  -e "s|__WORKSPACE__|${WORKSPACE_ROOT}|g" \
  "${SERVICE_TEMPLATE}" > "${TMP_FILE}"

install -m 0644 "${TMP_FILE}" "${TARGET_SERVICE}"
systemctl daemon-reload
systemctl enable "${SERVICE_NAME}"
systemctl restart "${SERVICE_NAME}"
systemctl --no-pager --full status "${SERVICE_NAME}" || true

echo "Installed and started ${SERVICE_NAME}"
echo "View logs with: journalctl -u ${SERVICE_NAME} -f"
