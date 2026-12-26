#!/usr/bin/env bash
# Run on the PC. Adds the home Wi-Fi to the Pi's built-in radio (wlan0) with a
# fixed address, next to the field AP "TennisRobot" on the USB adapter, which is
# not touched. The password is typed here, travels only over ssh and is stored
# by NetworkManager on the Pi (root only).
set -uo pipefail

SSID="${HOME_WIFI_SSID:-lsnetwork_5G}"
PI_IP="${PI_HOME_IP:-192.168.31.250}"
GATEWAY="${HOME_GATEWAY:-192.168.31.1}"
KEY="$HOME/.ssh/id_pi"
SSH=(ssh -o IdentityAgent=none -i "$KEY" -o ConnectTimeout=15 -o BatchMode=yes)

read -rsp "Κωδικός του Wi-Fi $SSID (δεν εμφανίζεται): " PASSWORD; echo
[ "${#PASSWORD}" -ge 8 ] || { echo "Ο κωδικός θέλει τουλάχιστον 8 χαρακτήρες."; exit 1; }

go_home() {
  for _ in 1 2 3 4 5; do nmcli -w 25 con up "$SSID" >/dev/null && return; sleep 3; done
  echo "Δεν γύρισε στο $SSID: διάλεξέ το από το μενού Wi-Fi."
}
trap go_home EXIT

echo "Σύνδεση για λίγο στο TennisRobot…"
nmcli -w 25 con up TennisRobot >/dev/null || { echo "Δεν βρέθηκε το TennisRobot."; exit 1; }
sleep 2

# sudo only sees this text: the password arrives on standard input.
REMOTE='IFS= read -r p
nmcli -t -f NAME con show | grep -qx tennis-robot-home && nmcli con delete tennis-robot-home >/dev/null
nmcli con add type wifi ifname wlan0 con-name tennis-robot-home ssid "$1" \
  wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$p" \
  ipv4.method manual ipv4.addresses "$2/24" ipv4.gateway "$3" ipv4.dns "$3" \
  connection.autoconnect yes >/dev/null || exit 1
if nmcli -w 40 con up tennis-robot-home >/dev/null; then echo "Το Pi μπήκε στο $1 ως $2"
else nmcli con delete tennis-robot-home >/dev/null; echo "Απέτυχε (λάθος κωδικός;). Δεν άλλαξε τίποτα στο Pi."; exit 1; fi'
printf '%s\n' "$PASSWORD" | timeout 75 "${SSH[@]}" thanos@10.42.0.1 \
  "sudo -n bash -c $(printf '%q' "$REMOTE") _ $(printf '%q %q %q' "$SSID" "$PI_IP" "$GATEWAY")"
status=$?
unset PASSWORD
go_home; trap - EXIT
[ $status -eq 0 ] || exit $status
sleep 3
ping -c2 -W2 "$PI_IP" >/dev/null && echo "ΟΚ: το Pi απαντάει στο $PI_IP" || echo "Το Pi δεν απαντάει ακόμα στο $PI_IP"
