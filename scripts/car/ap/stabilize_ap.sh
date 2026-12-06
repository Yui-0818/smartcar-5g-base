#!/usr/bin/env bash
# Harden Wi-Fi AP radio and SSH handshake reliability on Debian 12 Bookworm RPi.
# Idempotent and reversible. Run as root:
#   sudo -n bash stabilize_ap.sh
#   sudo -n bash stabilize_ap.sh --revert
set -u

if [ "$(id -u)" -ne 0 ]; then
  echo "ERROR: stabilize_ap.sh must run as root (sudo -n)"
  exit 1
fi

AP_CON="car-ap"
IFACE="wlan0"
DISPATCHER="/etc/NetworkManager/dispatcher.d/99-car-ap-no-powersave"
SSHD_DROPIN_DIR="/etc/ssh/sshd_config.d"
SSHD_DROPIN="$SSHD_DROPIN_DIR/99-car-ap-fast.conf"

find_bin() {
  local name="$1"
  local fallback="$2"
  if command -v "$name" >/dev/null 2>&1; then
    command -v "$name"
    return 0
  fi
  if [ -x "$fallback" ]; then
    echo "$fallback"
    return 0
  fi
  return 1
}

reload_sshd() {
  systemctl reload ssh >/dev/null 2>&1 || systemctl reload sshd >/dev/null 2>&1
}

apply_stabilize() {
  local iw_bin=""
  local sshd_bin=""
  local backup=""
  local had_prev=0

  echo "=== car AP stabilize ==="

  # 1. Disable wlan0 power saving immediately if iw and interface are available.
  if iw_bin="$(find_bin iw /usr/sbin/iw)"; then
    if [ -e "/sys/class/net/$IFACE" ]; then
      if "$iw_bin" dev "$IFACE" set power_save off >/dev/null 2>&1; then
        echo "iw: $IFACE power_save set off"
      else
        echo "WARN: $iw_bin dev $IFACE set power_save off returned non-zero (continuing)"
      fi
      "$iw_bin" dev "$IFACE" get power_save 2>/dev/null || true
    else
      echo "WARN: interface $IFACE not present; skipped immediate iw power_save"
    fi
  else
    echo "WARN: iw not found; skipped immediate power_save off"
  fi

  # 2. Persist powersave=2 (disable) on car-ap NetworkManager profile.
  if command -v nmcli >/dev/null 2>&1 && timeout 10 nmcli -g connection.id connection show "$AP_CON" >/dev/null 2>&1; then
    if timeout 20 nmcli connection modify "$AP_CON" 802-11-wireless.powersave 2; then
      echo "nmcli: $AP_CON 802-11-wireless.powersave=$(timeout 10 nmcli -g 802-11-wireless.powersave connection show "$AP_CON" 2>/dev/null || true)"
    else
      echo "ERROR: failed to set 802-11-wireless.powersave=2 on $AP_CON"
      exit 1
    fi
  else
    echo "WARN: connection $AP_CON not found; skipped nmcli powersave"
  fi

  # 3. Install NetworkManager dispatcher hook for wlan0 up across reboots.
  mkdir -p "$(dirname "$DISPATCHER")"
  cat > "$DISPATCHER" <<'EOF'
#!/bin/sh
# Keep wlan0 Wi-Fi power saving off when brought up so brcmfmac AP does not sleep.
IFACE="${1:-}"
ACTION="${2:-}"
if [ "$IFACE" = "wlan0" ] && [ "$ACTION" = "up" ]; then
  if [ -x /usr/sbin/iw ]; then
    /usr/sbin/iw dev wlan0 set power_save off >/dev/null 2>&1 || true
  elif command -v iw >/dev/null 2>&1; then
    iw dev wlan0 set power_save off >/dev/null 2>&1 || true
  fi
fi
exit 0
EOF
  chown root:root "$DISPATCHER"
  chmod 0755 "$DISPATCHER"
  echo "dispatcher: installed $DISPATCHER"

  # 4. Configure fast non-blocking sshd drop-in with pre-reload sshd -t validation & rollback.
  if ! sshd_bin="$(find_bin sshd /usr/sbin/sshd)"; then
    echo "ERROR: sshd binary not found; cannot validate sshd config"
    exit 1
  fi

  mkdir -p "$SSHD_DROPIN_DIR"
  if [ -f "$SSHD_DROPIN" ]; then
    had_prev=1
    backup="$(mktemp)"
    cp -p "$SSHD_DROPIN" "$backup"
  fi

  cat > "$SSHD_DROPIN" <<'EOF'
# Managed by scripts/car/ap/stabilize_ap.sh — prevent banner/auth stalls over AP.
UseDNS no
GSSAPIAuthentication no
MaxStartups 30:30:100
LoginGraceTime 20
EOF
  chown root:root "$SSHD_DROPIN"
  chmod 0644 "$SSHD_DROPIN"

  if ! "$sshd_bin" -t; then
    echo "ERROR: sshd -t validation failed; rolling back $SSHD_DROPIN"
    if [ "$had_prev" -eq 1 ] && [ -n "$backup" ] && [ -f "$backup" ]; then
      cp -f "$backup" "$SSHD_DROPIN"
    else
      rm -f "$SSHD_DROPIN"
    fi
    [ -n "$backup" ] && rm -f "$backup"
    exit 1
  fi
  [ -n "$backup" ] && rm -f "$backup"

  if ! reload_sshd; then
    echo "ERROR: sshd reload failed"
    exit 1
  fi
  echo "sshd: validated and reloaded $SSHD_DROPIN"
  echo "STABILIZE_OK"
}

revert_stabilize() {
  local sshd_bin=""
  echo "=== car AP stabilize revert ==="

  rm -f "$DISPATCHER" "$SSHD_DROPIN"
  if sshd_bin="$(find_bin sshd /usr/sbin/sshd)"; then
    if "$sshd_bin" -t; then
      reload_sshd || echo "WARN: sshd reload failed during revert"
    else
      echo "WARN: sshd -t returned non-zero during revert"
    fi
  fi

  if command -v nmcli >/dev/null 2>&1 && timeout 10 nmcli -g connection.id connection show "$AP_CON" >/dev/null 2>&1; then
    timeout 20 nmcli connection modify "$AP_CON" 802-11-wireless.powersave 0 || true
  fi

  echo "STABILIZE_REVERT_OK"
}

case "${1:-apply}" in
  apply|"")
    apply_stabilize
    ;;
  --revert)
    revert_stabilize
    ;;
  *)
    echo "usage: $0 [--revert]"
    exit 2
    ;;
esac
