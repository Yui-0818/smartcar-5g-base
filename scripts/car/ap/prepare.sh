#!/usr/bin/env bash
# Prepare a car-side Wi-Fi AP profile. Does NOT change the active connection.
# Safe to re-run. Run as the SSH user (it uses sudo -n only for nmcli).
set -u

BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STATE="$BASE/state"
HEALTH="$BASE/health"
mkdir -p "$STATE" "$HEALTH"
chmod 700 "$BASE" "$STATE" 2>/dev/null || true

SUDO=""
if [ "$(id -u)" -ne 0 ]; then SUDO="sudo -n"; fi
run() { if [ -n "$SUDO" ]; then $SUDO timeout 20 "$@"; else timeout 20 "$@"; fi; }

SSID_FILE="$STATE/ssid"
PSK_FILE="$STATE/psk"
if [ ! -s "$SSID_FILE" ]; then echo "5G-SMARTCAR-AP" > "$SSID_FILE"; fi
if [ ! -s "$PSK_FILE" ]; then
  tr -dc 'A-Za-z0-9' < /dev/urandom | head -c 12 > "$PSK_FILE"
fi
chmod 600 "$SSID_FILE" "$PSK_FILE" 2>/dev/null || true
SSID="$(cat "$SSID_FILE")"
PSK="$(cat "$PSK_FILE")"

echo "=== car AP prepare ==="
echo "SSID=$SSID"
echo "PSK=$PSK"

fail=0
if ! run nmcli -f WIFI-PROPERTIES.AP device show wlan0 2>/dev/null | grep -q 'yes'; then
  echo "FAIL: wlan0 AP property is not yes"; fail=1
fi
if ! /usr/sbin/iw list 2>/dev/null | grep -A20 'Supported interface modes' | grep -q '\* AP'; then
  echo "FAIL: phy does not list AP mode"; fail=1
fi
if [ ! -x /usr/sbin/dnsmasq ]; then echo "FAIL: dnsmasq missing"; fail=1; fi
if ! command -v systemd-run >/dev/null 2>&1; then echo "FAIL: systemd-run missing"; fail=1; fi
if ! command -v python3 >/dev/null 2>&1; then echo "FAIL: python3 missing"; fail=1; fi

ORIG="$(timeout 10 nmcli -t -f NAME,TYPE connection show --active | awk -F: '$2=="802-11-wireless"{print $1; exit}')"
echo "ORIG=$ORIG"
if [ -z "$ORIG" ]; then echo "FAIL: no active wifi connection"; fail=1; fi
if [ "$ORIG" = "car-ap" ]; then echo "FAIL: active connection is already car-ap"; fail=1; fi
if [ -n "$ORIG" ]; then
  AUTO="$(timeout 10 nmcli -g connection.autoconnect connection show "$ORIG" 2>/dev/null || true)"
  echo "ORIG_AUTOCONNECT=$AUTO"
  if [ "$AUTO" != "yes" ]; then
    echo "WARN: original profile autoconnect is not yes; reboot fallback will not work"
  fi
  echo "$ORIG" > "$STATE/orig_con"
fi

if [ "$fail" -ne 0 ]; then
  echo "PREPARE_FAILED"
  exit 1
fi

run nmcli connection delete car-ap >/dev/null 2>&1 || true
run nmcli connection add type wifi ifname wlan0 con-name car-ap autoconnect no ssid "$SSID" >/dev/null
run nmcli connection modify car-ap connection.autoconnect no
run nmcli connection modify car-ap 802-11-wireless.mode ap
run nmcli connection modify car-ap 802-11-wireless.band bg
run nmcli connection modify car-ap 802-11-wireless.channel 6
run nmcli connection modify car-ap wifi-sec.key-mgmt wpa-psk
run nmcli connection modify car-ap wifi-sec.psk "$PSK"
run nmcli connection modify car-ap ipv4.method shared
run nmcli connection modify car-ap ipv6.method disabled
run nmcli connection modify car-ap wifi.powersave 2

echo "--- profile ---"
for f in 802-11-wireless.mode 802-11-wireless.band 802-11-wireless.channel ipv4.method connection.autoconnect; do
  printf '%s=' "$f"
  run nmcli -g "$f" connection show car-ap 2>/dev/null || true
done

ok=1
[ "$(run nmcli -g 802-11-wireless.mode connection show car-ap 2>/dev/null)" = "ap" ] || ok=0
[ "$(run nmcli -g 802-11-wireless.band connection show car-ap 2>/dev/null)" = "bg" ] || ok=0
[ "$(run nmcli -g 802-11-wireless.channel connection show car-ap 2>/dev/null)" = "6" ] || ok=0
[ "$(run nmcli -g ipv4.method connection show car-ap 2>/dev/null)" = "shared" ] || ok=0
[ "$(run nmcli -g connection.autoconnect connection show car-ap 2>/dev/null)" = "no" ] || ok=0
if [ "$ok" -ne 1 ]; then
  echo "PREPARE_FAILED"
  exit 1
fi
echo "PREPARE_OK"
