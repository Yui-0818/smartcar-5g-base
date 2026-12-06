#!/usr/bin/env bash
# Set car-ap boot behavior. Does NOT switch the active connection.
# Usage: sudo -n bash set_boot_default.sh [on|off]
set -u

BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="${1:-on}"
case "$MODE" in
  on)  AC=yes; PRI=200 ;;
  off) AC=no;  PRI=0 ;;
  *) echo "usage: $0 [on|off]"; exit 2 ;;
esac

if [ "$(id -u)" -ne 0 ]; then
  echo "ERROR: run as root (sudo -n)"
  exit 1
fi
if ! timeout 10 nmcli -g connection.id connection show car-ap >/dev/null 2>&1; then
  echo "ERROR: connection car-ap not found; run prepare.sh first"
  exit 1
fi

if ! timeout 20 nmcli connection modify car-ap connection.autoconnect "$AC" connection.autoconnect-priority "$PRI"; then
  echo "ERROR: nmcli modify failed or timed out"
  exit 1
fi

if [ "$MODE" = "on" ] && [ -f "$BASE/stabilize_ap.sh" ]; then
  bash "$BASE/stabilize_ap.sh" || echo "WARN: stabilize_ap.sh failed (boot default already updated)"
fi

echo "car-ap autoconnect=$(timeout 10 nmcli -g connection.autoconnect connection show car-ap)"
echo "car-ap autoconnect-priority=$(timeout 10 nmcli -g connection.autoconnect-priority connection show car-ap)"
