#!/usr/bin/env bash
# Install the manual physical-sensors unit and its narrowly scoped polkit rule.
set -euo pipefail
export LC_ALL=C

if [ "${EUID}" -ne 0 ]; then
    echo "ERROR: run with sudo: sudo $0" >&2
    exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROOT_DIR="${TENNIS_ROBOT_ROOT:-$SCRIPT_DIR}"
SERVICE_USER="${TENNIS_ROBOT_SERVICE_USER:-${SUDO_USER:-}}"
if [ -z "$SERVICE_USER" ] || [ "$SERVICE_USER" = root ]; then
    echo "ERROR: set TENNIS_ROBOT_SERVICE_USER to the non-root robot account." >&2
    exit 1
fi
SERVICE_GROUP="$(id -gn "$SERVICE_USER")"
UNIT_TEMPLATE="$ROOT_DIR/config/systemd/tennis-robot-sensors.service.in"
RULE_TEMPLATE="$ROOT_DIR/config/polkit/49-tennis-robot-sensors.rules.in"
UNIT_TARGET="/etc/systemd/system/tennis-robot-sensors.service"
RULE_TARGET="/etc/polkit-1/rules.d/49-tennis-robot-sensors.rules"

case "$ROOT_DIR" in *[[:space:]@]*)
    echo "ERROR: repository path cannot contain whitespace or '@': $ROOT_DIR" >&2
    exit 1
esac
[ -f "$UNIT_TEMPLATE" ] || { echo "ERROR: missing $UNIT_TEMPLATE" >&2; exit 1; }
[ -f "$RULE_TEMPLATE" ] || { echo "ERROR: missing $RULE_TEMPLATE" >&2; exit 1; }
[ -x "$ROOT_DIR/scripts/run_pi_sensors.sh" ] || { echo "ERROR: sensor launcher is not executable" >&2; exit 1; }

unit_tmp="$(mktemp)"
rule_tmp="$(mktemp)"
trap 'rm -f "$unit_tmp" "$rule_tmp"' EXIT
sed -e "s|@ROOT@|$ROOT_DIR|g" -e "s|@USER@|$SERVICE_USER|g" -e "s|@GROUP@|$SERVICE_GROUP|g" "$UNIT_TEMPLATE" > "$unit_tmp"
sed -e "s|@USER@|$SERVICE_USER|g" "$RULE_TEMPLATE" > "$rule_tmp"
install -m 0644 "$unit_tmp" "$UNIT_TARGET"
install -m 0644 "$rule_tmp" "$RULE_TARGET"
systemctl daemon-reload
systemctl disable tennis-robot-sensors.service >/dev/null 2>&1 || true
echo "Installed $UNIT_TARGET (disabled at boot)"
echo "Installed restricted polkit rule for $SERVICE_USER"
