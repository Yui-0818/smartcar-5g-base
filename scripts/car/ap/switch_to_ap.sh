#!/usr/bin/env bash
# Activate the car-ap profile, wait for a client, auto-revert if none.
# Run detached as root:
#   sudo -n systemd-run --unit=car-ap-switch --collect /bin/bash switch_to_ap.sh
set -u

BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STATE="$BASE/state"
HEALTH="$BASE/health"
LOG="$STATE/switch.log"
mkdir -p "$STATE" "$HEALTH"
exec >>"$LOG" 2>&1
ts() { date '+%F %T'; }
log() { echo "[$(ts)] $*"; }

if [ "$(id -u)" -ne 0 ]; then
  echo "ERROR: switch_to_ap.sh must run as root"
  exit 1
fi

AP_CON="car-ap"
AUTO_UNIT="car-ap-autorevert"
HEALTH_UNIT="car-ap-health"
HEALTH_PORT=8088
WAIT_SECONDS=180

SSID="$(cat "$STATE/ssid" 2>/dev/null || echo 5G-SMARTCAR-AP)"
PSK="$(cat "$STATE/psk" 2>/dev/null || true)"
ORIG="$(cat "$STATE/orig_con" 2>/dev/null || true)"
if [ -z "$ORIG" ]; then
  ORIG="$(nmcli -t -f NAME,TYPE connection show --active | awk -F: '$2=="802-11-wireless"{print $1; exit}')"
fi
if [ -z "$PSK" ] || [ -z "$ORIG" ]; then
  log "ERROR: missing psk/orig; run prepare.sh first"
  echo "FAIL no-prepare $(ts)" > "$STATE/status"
  exit 1
fi
if [ "$ORIG" = "$AP_CON" ]; then
  log "ERROR: active connection is already $AP_CON"
  exit 1
fi

echo "$ORIG" > "$STATE/orig_con"
rm -f "$STATE/success" "$STATE/aborted"
echo "SWITCHING $(ts)" > "$STATE/status"

log "=== start orig=$ORIG ssid=$SSID ==="

# Give the launching ssh command time to return cleanly before the radio switches.
sleep 5

if ! timeout 10 nmcli -g 802-11-wireless.mode connection show "$AP_CON" 2>/dev/null | grep -qx ap; then
  log "ERROR: $AP_CON profile missing or not AP mode; run prepare.sh"
  echo "FAIL profile $(ts)" > "$STATE/status"
  exit 1
fi

# Independent hard rollback: if this script dies, the timer still restores STA.
systemctl stop "$AUTO_UNIT.timer" >/dev/null 2>&1 || true
systemctl reset-failed "$AUTO_UNIT.service" "$AUTO_UNIT.timer" >/dev/null 2>&1 || true
if ! systemd-run --unit="$AUTO_UNIT" --on-active=300 --collect /bin/bash "$BASE/revert.sh" --auto >>"$LOG" 2>&1; then
  log "ERROR: cannot schedule auto-revert; refusing to switch"
  echo "FAIL autorevert $(ts)" > "$STATE/status"
  exit 1
fi
log "auto-revert scheduled (+300s)"

if [ -f "$BASE/stabilize_ap.sh" ]; then
  log "applying AP/sshd stabilization"
  bash "$BASE/stabilize_ap.sh" >>"$LOG" 2>&1 || log "WARN: stabilize_ap.sh failed (continuing switch)"
fi

# This drops the current ssh session.
log "activating $AP_CON"
if ! timeout 60 nmcli connection up "$AP_CON" >>"$LOG" 2>&1; then
  log "ERROR: nmcli up failed"
  bash "$BASE/revert.sh" --force >>"$LOG" 2>&1
  echo "FAIL activate $(ts)" > "$STATE/status"
  exit 1
fi

if [ -f "$STATE/aborted" ]; then
  log "ERROR: abort flag present after activation; reverting"
  bash "$BASE/revert.sh" --force >>"$LOG" 2>&1
  exit 1
fi

ok=0
i=0
while [ "$i" -lt $((WAIT_SECONDS / 3)) ]; do
  i=$((i + 1))
  sleep 3
  st="$(timeout 10 nmcli -g GENERAL.STATE device show wlan0 2>/dev/null | awk '{print $1}')"
  typ="$(/usr/sbin/iw dev wlan0 info 2>/dev/null | awk '/type/{print $2}')"
  ncli="$(/usr/sbin/iw dev wlan0 station dump 2>/dev/null | grep -c '^Station')"
  ip4="$(ip -4 -o addr show wlan0 2>/dev/null | awk '{print $4}')"
  log "wait[$i] state=$st type=$typ clients=$ncli ip=$ip4"
  if [ -f "$STATE/aborted" ]; then
    log "abort flag detected during wait; stopping"
    exit 1
  fi
  if [ "$st" = "100" ] && [ "$typ" = "AP" ] && [ "$ncli" -ge 1 ]; then
    ok=1
    break
  fi
done

if [ "$ok" -eq 1 ]; then
  echo "AP_OK $(ts) http://10.42.0.1:${HEALTH_PORT}/" > "$STATE/status"
  echo "success $(ts)" > "$STATE/success"
  systemctl stop "$AUTO_UNIT.timer" >/dev/null 2>&1 || true
  echo "<h1>car AP ok</h1><p>$(ts)</p>" > "$HEALTH/index.html"
  systemctl stop "$HEALTH_UNIT" >/dev/null 2>&1 || true
  systemctl reset-failed "$HEALTH_UNIT.service" >/dev/null 2>&1 || true
  systemd-run --unit="$HEALTH_UNIT" --collect python3 -m http.server "$HEALTH_PORT" \
    --bind 10.42.0.1 --directory "$HEALTH" >>"$LOG" 2>&1 \
    || log "WARN: health server failed to start"
  ip -4 addr show wlan0 >>"$LOG" 2>&1
  /usr/sbin/iw dev wlan0 get power_save >>"$LOG" 2>&1 || true
  log "SUCCESS: AP up with client; health http://10.42.0.1:${HEALTH_PORT}/"
  exit 0
fi

log "TIMEOUT: no client within ${WAIT_SECONDS}s; reverting"
echo "ROLLBACK $(ts)" > "$STATE/status"
bash "$BASE/revert.sh" --force >>"$LOG" 2>&1
exit 1
