#!/usr/bin/env bash
# Restore the original STA connection and stop the AP health server.
# Auto mode (used by the hard rollback timer) is a no-op if success flag exists.
set -u

BASE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STATE="$BASE/state"
LOG="$STATE/revert.log"
mkdir -p "$STATE"
exec >>"$LOG" 2>&1
ts() { date '+%F %T'; }
log() { echo "[$(ts)] $*"; }

MODE="${1:-manual}"
AP_CON="car-ap"
AUTO_UNIT="car-ap-autorevert"
HEALTH_UNIT="car-ap-health"

if [ "$MODE" = "--auto" ] && [ -f "$STATE/success" ]; then
  log "auto-revert skipped (success flag present)"
  exit 0
fi

ORIG="$(cat "$STATE/orig_con" 2>/dev/null || true)"
if [ -z "$ORIG" ]; then
  ORIG="$(timeout 10 nmcli -t -f NAME,TYPE connection show --active | awk -F: '$2=="802-11-wireless"{print $1; exit}')"
fi
if [ -z "$ORIG" ] || [ "$ORIG" = "$AP_CON" ]; then
  log "ERROR: no usable original connection (orig=$ORIG)"
  exit 1
fi

log "revert start mode=$MODE orig=$ORIG"
echo "aborted $(ts)" > "$STATE/aborted"
systemctl stop "$HEALTH_UNIT" >/dev/null 2>&1 || true
systemctl stop "$AUTO_UNIT.timer" >/dev/null 2>&1 || true

cur="$(timeout 10 nmcli -t -f NAME,TYPE connection show --active | awk -F: '$2=="802-11-wireless"{print $1; exit}')"
if [ "$cur" = "$AP_CON" ]; then
  if timeout 60 nmcli connection up "$ORIG" >>"$LOG" 2>&1; then
    log "restored $ORIG"
  else
    log "ERROR: failed to restore $ORIG"
    echo "REVERT_FAILED $(ts)" > "$STATE/status"
    exit 1
  fi
else
  log "current=$cur; no switch to undo"
fi
rm -f "$STATE/success"
echo "REVERTED $(ts)" > "$STATE/status"
exit 0
