#!/bin/bash
set -euo pipefail

DEFAULT_BIN=$(ls -t "$(dirname "${BASH_SOURCE[0]}")"/../build.proto/wican-fw_*.bin "$(dirname "${BASH_SOURCE[0]}")"/../build.eb-fd/wican-fw_*.bin "$(dirname "${BASH_SOURCE[0]}")"/../build.v300/wican-fw_*.bin 2>/dev/null | head -1 || true)
BIN="$DEFAULT_BIN"
OTA_URL="http://192.168.80.1/upload/ota.bin"
PAGE_URL="http://192.168.80.1/"
WIFI_PASS="@meatpi#"
RESUME_SSID=$(nmcli -t -f active,ssid dev wifi 2>/dev/null | grep '^yes:' | head -1 | cut -d: -f2- || true)
STATIC_IP="192.168.80.100/24"
DEVICE_HOST="192.168.80.1"
STATUS_URL="http://192.168.80.1/check_status"
FLASH_WAIT_MAX=120
BOOT_WAIT_MAX=180
WICAN_SEARCH_STRING="^WiCAN_"
# WiCAN AP SSIDs to skip (exact match).
SKIP_SSIDS=(
  "WiCAN_68ee8f5a6399"
)
declare -A REPORTED_SKIPPED=()
CONTINUOUS=0
LAST_DEVICE_PORT=3333

usage() {
  cat <<EOF
Usage: $0 [--bin <bin path>] [--continuous]

  --bin <bin path>   Flash this firmware binary instead of the newest
                     build.*/wican-fw_*.bin
  --continuous       Watch for newly appearing WiCAN APs, verify each one,
                     flash only if needed, then blink its CONNECTED_LED
                     5 times via GVRET
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --bin)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --bin requires a bin path" >&2
        exit 1
      fi
      BIN="$2"
      shift 2
      ;;
    --continuous)
      CONTINUOUS=1
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: unknown argument: $1" >&2
      usage >&2
      exit 1
      ;;
  esac
done

if [[ ! -f "$BIN" ]]; then
  echo "ERROR: Firmware binary not found at $BIN" >&2
  exit 1
fi

# GIT_SHA is embedded without dots and appended to the binary name:
# wican-fw_<hw>_<git describe --tags --always --dirty with dots removed>.bin
BIN_VERSION_NORM=$(basename "$BIN" | sed -E 's/^wican-fw_[^_]+_(.*)\.bin$/\1/')

if ! command -v nmcli >/dev/null 2>&1; then
  echo "ERROR: nmcli not found" >&2
  exit 1
fi

WIFI_IF=$(nmcli -t -f DEVICE,TYPE dev status | grep ':wifi$' | head -1 | cut -d: -f1)
if [[ -z "$WIFI_IF" ]]; then
  echo "ERROR: No WiFi interface found" >&2
  exit 1
fi
echo "Using WiFi interface: $WIFI_IF"

cleanup_conn() {
  local name="$1"
  nmcli connection down "$name" 2>/dev/null || true
  nmcli connection delete "$name" 2>/dev/null || true
}

connect_ssid() {
  local ssid="$1" conn_name="$2"
  cleanup_conn "$conn_name" 2>/dev/null || true
  nmcli connection add type wifi con-name "$conn_name" ssid "$ssid" \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$WIFI_PASS" wifi-sec.psk-flags 0 \
    autoconnect no 2>/dev/null
  nmcli connection modify "$conn_name" \
    ipv4.method manual ipv4.addresses "$STATIC_IP" ipv4.never-default true
  timeout 45 nmcli connection up "$conn_name" >/dev/null 2>&1 || return 1
  sleep 3
}

wait_for_http() {
  local max_secs="$1"
  for i in $(seq 1 $max_secs); do
    CODE=$(curl -s -o /dev/null -w "%{http_code}" --connect-timeout 2 --max-time 4 "$PAGE_URL" 2>/dev/null || true)
    if [[ "$CODE" != "000" ]]; then
      echo "$CODE"
      return 0
    fi
    sleep 1
  done
  echo "000"
  return 1
}

get_ssids() {
  local obj_path ssid skip last_seen
  local wifi_dbus_path="" prev_last_scan="" last_scan="" scan_filter=0 prev_scan_sec=0
  local deadline last_request
  local have_busctl=0
  if command -v busctl >/dev/null 2>&1; then
    have_busctl=1
  fi

  if [[ $have_busctl -eq 1 ]]; then
    wifi_dbus_path=$(timeout 2 busctl --system call org.freedesktop.NetworkManager \
      /org/freedesktop/NetworkManager org.freedesktop.NetworkManager \
      GetDeviceByIpIface s "$WIFI_IF" 2>/dev/null | awk '{print $2}' | tr -d '"' || true)
    if [[ "$wifi_dbus_path" == /* ]]; then
      prev_last_scan=$(timeout 2 busctl --system get-property org.freedesktop.NetworkManager \
        "$wifi_dbus_path" org.freedesktop.NetworkManager.Device.Wireless LastScan 2>/dev/null \
        | awk '{print $2}' || true)
    else
      wifi_dbus_path=""
    fi
  fi

  if [[ -n "$wifi_dbus_path" && "$prev_last_scan" =~ ^-?[0-9]+$ ]]; then
    # NetworkManager/wpa_supplicant keep missed APs in the scan list for a while.
    # LastScan and AccessPoint.LastSeen use the same NetworkManager clock, but
    # LastScan is reported in milliseconds while LastSeen is in seconds, so
    # convert LastScan to seconds before comparing them.
    prev_scan_sec=$(( prev_last_scan / 1000 ))
    deadline=$((SECONDS + 10))
    last_request=$((SECONDS - 4))
    while (( SECONDS < deadline )); do
      last_scan=$(timeout 2 busctl --system get-property org.freedesktop.NetworkManager \
        "$wifi_dbus_path" org.freedesktop.NetworkManager.Device.Wireless LastScan 2>/dev/null \
        | awk '{print $2}' || true)
      if [[ "$last_scan" =~ ^-?[0-9]+$ ]] && (( last_scan > prev_last_scan )); then
        scan_filter=1
        sleep 1
        break
      fi
      if (( SECONDS - last_request >= 4 )); then
        timeout 10 nmcli dev wifi rescan >/dev/null 2>&1 || true
        last_request=$SECONDS
      fi
      sleep 1
    done
  else
    # Older NetworkManager/busctl, or Wi-Fi device lookup failed: fall back to
    # the original scan-and-list behavior without stale filtering.
    timeout 10 nmcli dev wifi rescan >/dev/null 2>&1 || true
    sleep 2
  fi

  local fresh_list="" stale_list=""
  while IFS=: read -r obj_path ssid; do
    [[ -z "$ssid" ]] && continue
    [[ "$ssid" =~ $WICAN_SEARCH_STRING ]] || continue
    for skip in ${SKIP_SSIDS[@]+"${SKIP_SSIDS[@]}"}; do
      if [[ "$ssid" == "$skip" ]]; then
        if [[ -z "${REPORTED_SKIPPED[$ssid]+x}" ]]; then
          echo "Skipping excluded SSID: $ssid" >&2
          REPORTED_SKIPPED["$ssid"]=1
        fi
        continue 2
      fi
    done
    if [[ $scan_filter -eq 1 ]]; then
      last_seen=$(timeout 2 busctl --system get-property org.freedesktop.NetworkManager "$obj_path" \
        org.freedesktop.NetworkManager.AccessPoint LastSeen 2>/dev/null | awk '{print $2}' || true)
      if [[ "$last_seen" =~ ^-?[0-9]+$ ]] && (( last_seen < prev_scan_sec )); then
        stale_list+="$ssid"$'\n'
        continue
      fi
    fi
    fresh_list+="$ssid"$'\n'
  done < <(timeout 10 nmcli -t -f DBUS-PATH,SSID dev wifi list 2>/dev/null || true)

  # NetworkManager only advances AccessPoint.LastSeen when it receives a
  # supplicant update, which does not happen for every live AP on a scan.
  # If every AP looks stale, prefer the unfiltered list so live networks are
  # not hidden.
  if [[ $scan_filter -eq 1 && -n "$fresh_list" ]]; then
    printf '%s' "$fresh_list" | sort -u
  else
    printf '%s%s' "$fresh_list" "$stale_list" | sort -u
  fi
}

flash_connected() {
  local ssid="$1"
  local CODE HTTP_CODE

  echo ""
  echo "=== Flashing '$ssid' ==="

  CODE=$(wait_for_http 30 || true)
  if [[ "$CODE" != "200" ]]; then
    echo "Device at $DEVICE_HOST not serving HTTP (got $CODE), skipping."
    return 1
  fi
  echo "Device web interface is up (HTTP 200)"

  echo "Flashing firmware..."
  HTTP_CODE=$(curl -s -o /tmp/ota_resp.txt -w "%{http_code}" \
    --connect-timeout 10 --max-time 120 \
    -H "Expect:" \
    -F "ota_file=@${BIN}" \
    "$OTA_URL" || true)

  if [[ "$HTTP_CODE" != "303" ]]; then
    echo "Flash FAILED (HTTP $HTTP_CODE) for '$ssid'"
    rm -f /tmp/ota_resp.txt
    return 1
  fi
  echo "Flash SUCCESS (HTTP 303) for '$ssid'"
  echo "  Response: $(cat /tmp/ota_resp.txt 2>/dev/null | head -c 200)"
  rm -f /tmp/ota_resp.txt
  return 0
}

verify_connected() {
  local ssid="$1" max_secs="${2:-$BOOT_WAIT_MAX}"
  local CODE STATUS GIT_VERSION GIT_VERSION_NORM

  echo ""
  echo "=== Verifying '$ssid' ==="

  CODE=$(wait_for_http "$max_secs" || true)
  if [[ "$CODE" != "200" ]]; then
    echo "FAILED: device did not answer within ${max_secs}s (HTTP $CODE)."
    echo "        It may need a power cycle."
    return 1
  fi

  STATUS=$(curl -s --connect-timeout 5 "$STATUS_URL" || true)
  GIT_VERSION=$(printf '%s' "$STATUS" | grep -oE '"git_version"[[:space:]]*:[[:space:]]*"[^"]*"' | head -1 | sed -E 's/.*"([^"]*)"$/\1/' || true)
  LAST_DEVICE_PORT=$(printf '%s' "$STATUS" | grep -oE '"port"[[:space:]]*:[[:space:]]*[0-9]+' | head -1 | grep -oE '[0-9]+$' || true)
  if [[ ! "$LAST_DEVICE_PORT" =~ ^[0-9]+$ ]]; then
    LAST_DEVICE_PORT=3333
  fi
  GIT_VERSION_NORM="${GIT_VERSION//./}"
  if [[ -n "$GIT_VERSION" && "$GIT_VERSION_NORM" == "$BIN_VERSION_NORM" ]]; then
    echo "VERIFIED: git_version '$GIT_VERSION' matches binary release '$BIN_VERSION_NORM'"
    return 0
  fi

  echo "FAILED: git_version '$GIT_VERSION' does not match binary release '$BIN_VERSION_NORM'"
  return 1
}

ensure_conn_up() {
  local conn_name="$1"
  if nmcli -t -f GENERAL.STATE connection show "$conn_name" 2>/dev/null \
      | grep -Eq '\(connected\)|activated'; then
    return 0
  fi
  # Reactivate the existing connection profile; do not delete/re-add it.
  timeout 15 nmcli connection up "$conn_name" >/dev/null 2>&1 || true
}

wait_for_ota_reboot() {
  local conn_name="$1" max_secs="${2:-$BOOT_WAIT_MAX}"
  local i CODE

  echo "Waiting for OTA reboot (up to ${max_secs}s)..."
  # The firmware schedules its restart ~2s after the OTA response. Wait for
  # the old firmware to stop answering so verify does not check the old image.
  for i in $(seq 1 15); do
    CODE=$(curl -s -o /dev/null -w "%{http_code}" --connect-timeout 2 --max-time 4 "$PAGE_URL" 2>/dev/null || true)
    if [[ "$CODE" == "000" ]]; then
      break
    fi
    sleep 1
  done

  for ((i = 0; i < max_secs; i++)); do
    CODE=$(curl -s -o /dev/null -w "%{http_code}" --connect-timeout 2 --max-time 4 "$PAGE_URL" 2>/dev/null || true)
    if [[ "$CODE" == "200" ]]; then
      echo "Device is back online after OTA reboot (HTTP 200)."
      return 0
    fi
    if (( i > 0 && i % 5 == 0 )); then
      ensure_conn_up "$conn_name"
    fi
    sleep 1
  done
  echo "FAILED: device did not return after OTA reboot within ${max_secs}s."
  return 1
}

blink_connected_led() {
  local port="$1"
  local i
  echo "Blinking CONNECTED_LED 5 times via GVRET at $DEVICE_HOST:$port..."
  for i in $(seq 1 5); do
    if ! python3 -c 'import socket,sys,time; s=socket.create_connection((sys.argv[1], int(sys.argv[2])), timeout=5); time.sleep(0.5); s.close()' "$DEVICE_HOST" "$port"; then
      echo "FAILED: GVRET connection $i/5 failed"
      return 1
    fi
    echo "  GVRET blink $i/5"
    sleep 0.5
  done
  echo "CONNECTED_LED flashed 5 times"
}

if [[ "$CONTINUOUS" -eq 1 ]]; then
  echo "Continuous mode: waiting for new WiCAN_* networks (Ctrl-C to stop)..."
  declare -A known_ssids=() tried_ssids=()
  CONN_NAME="wican_continuous"
  last_visible="__unset__"
  while true; do
    SCAN=$(get_ssids || true)
    declare -A current_ssids=()
    if [[ -n "$SCAN" ]]; then
      while IFS= read -r ssid; do
        [[ -n "$ssid" ]] && current_ssids["$ssid"]=1
      done <<< "$SCAN"
    fi
    if [[ "${SCAN:-}" != "$last_visible" ]]; then
      if [[ -z "$SCAN" ]]; then
        echo "No WiCAN_* networks visible; waiting..."
      else
        echo "Visible WiCAN_* networks: $(printf '%s' "$SCAN" | tr '\n' ' ')"
      fi
      last_visible="$SCAN"
    fi
    for ssid in "${!current_ssids[@]}"; do
      [[ -n "${tried_ssids[$ssid]+x}" ]] && continue
      [[ -n "${known_ssids[$ssid]+x}" ]] && continue
      echo ""
      echo "New WiCAN_* network: $ssid"
      if ! connect_ssid "$ssid" "$CONN_NAME"; then
        echo "FAILED to connect to '$ssid', skipping."
        cleanup_conn "$CONN_NAME"
        continue
      fi
      echo "Connected to '$ssid'"

      verified=0
      if verify_connected "$ssid" 30; then
        verified=1
        echo "Firmware is already current; skipping flash."
      elif flash_connected "$ssid"; then
        if wait_for_ota_reboot "$CONN_NAME" "$BOOT_WAIT_MAX"; then
          if verify_connected "$ssid" 10; then
            verified=1
          fi
        fi
      fi

      if [[ $verified -eq 1 ]]; then
        blink_connected_led "$LAST_DEVICE_PORT" || true
        tried_ssids["$ssid"]=1
      fi
      cleanup_conn "$CONN_NAME"
      echo "Disconnected from '$ssid'"
      echo "=== Done with '$ssid' ==="
    done
    known_ssids=()
    for ssid in "${!current_ssids[@]}"; do
      known_ssids["$ssid"]=1
    done
    sleep 5
  done
fi

echo "Scanning for WiCAN_* networks..."
SSIDS=$(get_ssids)

if [[ -z "$SSIDS" ]]; then
  echo "No WiCAN_* networks found."
  exit 0
fi

echo "Found networks:"
echo "$SSIDS"
echo "---"
echo "=== Processing networks (verify first, flash only if needed) ==="
current_count=0
flashed_count=0
flash_fail_count=0
verify_count=0
verify_fail_count=0
CONN_NAME="wican_flash"

while IFS= read -r ssid; do
  [[ -z "$ssid" ]] && continue
  echo ""
  echo "=== Processing '$ssid' ==="
  if ! connect_ssid "$ssid" "$CONN_NAME"; then
    echo "FAILED to connect to '$ssid', skipping."
    cleanup_conn "$CONN_NAME"
    ((verify_fail_count += 1))
    continue
  fi
  echo "Connected to '$ssid'"

  verified=0
  if verify_connected "$ssid" 30; then
    verified=1
    ((current_count += 1))
    echo "Firmware is already current; skipping flash."
  elif flash_connected "$ssid"; then
    ((flashed_count += 1))
    if wait_for_ota_reboot "$CONN_NAME" "$BOOT_WAIT_MAX"; then
      if verify_connected "$ssid" 10; then
        verified=1
      fi
    fi
  else
    ((flash_fail_count += 1))
  fi

  if [[ $verified -eq 1 ]]; then
    ((verify_count += 1))
  else
    ((verify_fail_count += 1))
  fi
  cleanup_conn "$CONN_NAME"
  echo "Disconnected from '$ssid'"
  sleep 2
done <<< "$SSIDS"

echo ""
echo "=== Overall: $current_count current, $flashed_count flashed, $verify_count verified, $flash_fail_count flash-failures, $verify_fail_count failures ==="
echo ""
echo "Reconnecting to $RESUME_SSID..."
if ! timeout 60 nmcli dev wifi connect "$RESUME_SSID" 2>&1; then
  echo "WARNING: Failed to reconnect to $RESUME_SSID, retrying..."
  sleep 5
  timeout 60 nmcli dev wifi connect "$RESUME_SSID" 2>&1 || echo "WARNING: Still failed to reconnect to $RESUME_SSID"
fi
echo "Done."
