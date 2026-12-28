#!/usr/bin/env bash
set -euo pipefail

IFACE="${1:-enp2s0}"
INTERVAL="${2:-0.2}"

if [[ "$IFACE" == "-h" || "$IFACE" == "--help" ]]; then
  cat <<'EOF'
Usage:
  ./scripts/watch_nic.bash [interface] [interval_sec]

Examples:
  ./scripts/watch_nic.bash           # monitor enp2s0 every 0.2s
  ./scripts/watch_nic.bash enp3s0    # monitor enp3s0 every 0.2s
  ./scripts/watch_nic.bash enp2s0 0.1
EOF
  exit 0
fi

SYS_NET="/sys/class/net/${IFACE}"
if [[ ! -d "$SYS_NET" ]]; then
  echo "Error: network interface '${IFACE}' not found under /sys/class/net." >&2
  exit 1
fi

# ANSI color codes (enabled automatically when stdout is a terminal)
if [[ -t 1 ]]; then
  C_RESET=$'\033[0m'
  C_BOLD=$'\033[1m'
  C_GREEN=$'\033[1;32m'
  C_CYAN=$'\033[1;36m'
  C_YELLOW=$'\033[1;33m'
  C_RED=$'\033[1;31m'
  C_BG_RED=$'\033[1;37;41m'
  C_BG_YELLOW=$'\033[1;30;43m'
  C_BG_ERR=$'\033[1;33;41m'
else
  C_RESET="" C_BOLD="" C_GREEN="" C_CYAN="" C_YELLOW="" C_RED=""
  C_BG_RED="" C_BG_YELLOW="" C_BG_ERR=""
fi

read_val() {
  cat "$1" 2>/dev/null || echo "?"
}

calc_delta() {
  local start="$1" now="$2"
  if [[ "$start" =~ ^[0-9]+$ && "$now" =~ ^[0-9]+$ ]]; then
    echo $((now - start))
  else
    echo "?"
  fi
}

start_cnt="$(read_val "${SYS_NET}/carrier_changes")"
start_rx_err="$(read_val "${SYS_NET}/statistics/rx_errors")"
start_tx_err="$(read_val "${SYS_NET}/statistics/tx_errors")"
start_rx_drop="$(read_val "${SYS_NET}/statistics/rx_dropped")"

prev_c=""
prev_cnt=""
prev_rx_err=""
prev_tx_err=""
prev_rx_drop=""
down_events=0

cleanup() {
  local end_cnt end_rx_err end_tx_err end_rx_drop
  local d_cnt d_rx_err d_tx_err d_rx_drop
  end_cnt="$(read_val "${SYS_NET}/carrier_changes")"
  end_rx_err="$(read_val "${SYS_NET}/statistics/rx_errors")"
  end_tx_err="$(read_val "${SYS_NET}/statistics/tx_errors")"
  end_rx_drop="$(read_val "${SYS_NET}/statistics/rx_dropped")"

  d_cnt="$(calc_delta "$start_cnt" "$end_cnt")"
  d_rx_err="$(calc_delta "$start_rx_err" "$end_rx_err")"
  d_tx_err="$(calc_delta "$start_tx_err" "$end_tx_err")"
  d_rx_drop="$(calc_delta "$start_rx_drop" "$end_rx_drop")"

  local summary_color="$C_GREEN"
  local verdict="OK"
  if [[ "$down_events" -gt 0 || "$d_cnt" != "0" || "$d_rx_err" != "0" || "$d_tx_err" != "0" || "$d_rx_drop" != "0" ]]; then
    summary_color="$C_BG_RED"
    verdict="ISSUES DETECTED"
  fi

  printf "\n%s[%s] %s | %s | carrier_changes=+%s | down_events=%d | rx_err=+%s | tx_err=+%s | rx_drop=+%s%s\n" \
    "$summary_color" "$(date +%H:%M:%S.%3N)" "$verdict" "$IFACE" \
    "$d_cnt" "$down_events" "$d_rx_err" "$d_tx_err" "$d_rx_drop" "$C_RESET"
  exit 0
}

trap cleanup INT TERM

printf "%sMonitoring %s every %ss (baseline: changes=%s rx_err=%s tx_err=%s rx_drop=%s). Press Ctrl+C to stop.%s\n" \
  "$C_CYAN" "$IFACE" "$INTERVAL" "$start_cnt" "$start_rx_err" "$start_tx_err" "$start_rx_drop" "$C_RESET"

while true; do
  c="$(read_val "${SYS_NET}/carrier")"
  cnt="$(read_val "${SYS_NET}/carrier_changes")"
  spd="$(read_val "${SYS_NET}/speed")"
  rx_err="$(read_val "${SYS_NET}/statistics/rx_errors")"
  tx_err="$(read_val "${SYS_NET}/statistics/tx_errors")"
  rx_drop="$(read_val "${SYS_NET}/statistics/rx_dropped")"

  d_cnt="$(calc_delta "$start_cnt" "$cnt")"
  d_rx_err="$(calc_delta "$start_rx_err" "$rx_err")"
  d_tx_err="$(calc_delta "$start_tx_err" "$tx_err")"
  d_rx_drop="$(calc_delta "$start_rx_drop" "$rx_drop")"
  ts="$(date +%H:%M:%S.%3N)"

  if [[ -z "$prev_c" ]]; then
    if [[ "$c" != "1" ]]; then
      down_events=$((down_events + 1))
      printf "%s[%s] [LINK DOWN!] %s=DOWN speed=%sMb changes=%s(+%s) rx_err=%s(+%s) tx_err=%s(+%s) rx_drop=%s(+%s)%s\n" \
        "$C_BG_RED" "$ts" "$IFACE" "$spd" "$cnt" "$d_cnt" "$rx_err" "$d_rx_err" "$tx_err" "$d_tx_err" "$rx_drop" "$d_rx_drop" "$C_RESET"
    else
      printf "%s[%s] [INIT UP]    %s=UP speed=%sMb changes=%s(+%s) rx_err=%s(+%s) tx_err=%s(+%s) rx_drop=%s(+%s)%s\n" \
        "$C_GREEN" "$ts" "$IFACE" "$spd" "$cnt" "$d_cnt" "$rx_err" "$d_rx_err" "$tx_err" "$d_tx_err" "$rx_drop" "$d_rx_drop" "$C_RESET"
    fi
    prev_c="$c"; prev_cnt="$cnt"; prev_rx_err="$rx_err"; prev_tx_err="$tx_err"; prev_rx_drop="$rx_drop"
  else
    is_down=0
    is_flap=0
    is_err=0
    [[ "$c" != "1" ]] && is_down=1
    [[ "$cnt" != "$prev_cnt" ]] && is_flap=1
    [[ "$rx_err" != "$prev_rx_err" || "$tx_err" != "$prev_tx_err" || "$rx_drop" != "$prev_rx_drop" ]] && is_err=1

    if [[ "$c" != "$prev_c" || "$is_flap" -eq 1 || "$is_err" -eq 1 ]]; then
      if [[ "$is_down" -eq 1 && "$prev_c" == "1" ]]; then
        down_events=$((down_events + 1))
      fi

      if [[ "$is_down" -eq 1 ]]; then
        printf "\n%s[%s] [LINK DOWN!] %s=DOWN speed=%sMb changes=%s(+%s) rx_err=%s(+%s) tx_err=%s(+%s) rx_drop=%s(+%s)%s\n" \
          "$C_BG_RED" "$ts" "$IFACE" "$spd" "$cnt" "$d_cnt" "$rx_err" "$d_rx_err" "$tx_err" "$d_tx_err" "$rx_drop" "$d_rx_drop" "$C_RESET"
      elif [[ "$is_err" -eq 1 ]]; then
        printf "\n%s[%s] [NIC ERROR!] %s=UP speed=%sMb changes=%s(+%s) rx_err=%s(+%s) tx_err=%s(+%s) rx_drop=%s(+%s)%s\n" \
          "$C_BG_ERR" "$ts" "$IFACE" "$spd" "$cnt" "$d_cnt" "$rx_err" "$d_rx_err" "$tx_err" "$d_tx_err" "$rx_drop" "$d_rx_drop" "$C_RESET"
      else
        printf "\n%s[%s] [LINK FLAP/UP] %s=UP speed=%sMb changes=%s(+%s) rx_err=%s(+%s) tx_err=%s(+%s) rx_drop=%s(+%s)%s\n" \
          "$C_BG_YELLOW" "$ts" "$IFACE" "$spd" "$cnt" "$d_cnt" "$rx_err" "$d_rx_err" "$tx_err" "$d_tx_err" "$rx_drop" "$d_rx_drop" "$C_RESET"
      fi

      prev_c="$c"; prev_cnt="$cnt"; prev_rx_err="$rx_err"; prev_tx_err="$tx_err"; prev_rx_drop="$rx_drop"
    else
      if [[ "$is_down" -eq 1 ]]; then
        printf "\r%s[%s] %s=DOWN    speed=%sMb changes=%s(+%s) rx_err=%s(+%s) tx_err=%s(+%s) rx_drop=%s(+%s)%s   " \
          "$C_RED" "$ts" "$IFACE" "$spd" "$cnt" "$d_cnt" "$rx_err" "$d_rx_err" "$tx_err" "$d_tx_err" "$rx_drop" "$d_rx_drop" "$C_RESET"
      elif [[ "$d_cnt" != "0" || "$d_rx_err" != "0" || "$d_tx_err" != "0" || "$d_rx_drop" != "0" ]]; then
        printf "\r%s[%s] %s=UP(!)   speed=%sMb changes=%s(+%s) rx_err=%s(+%s) tx_err=%s(+%s) rx_drop=%s(+%s)%s   " \
          "$C_YELLOW" "$ts" "$IFACE" "$spd" "$cnt" "$d_cnt" "$rx_err" "$d_rx_err" "$tx_err" "$d_tx_err" "$rx_drop" "$d_rx_drop" "$C_RESET"
      else
        printf "\r%s[%s] %s=UP      speed=%sMb changes=%s(+%s) rx_err=%s(+%s) tx_err=%s(+%s) rx_drop=%s(+%s)%s   " \
          "$C_GREEN" "$ts" "$IFACE" "$spd" "$cnt" "$d_cnt" "$rx_err" "$d_rx_err" "$tx_err" "$d_tx_err" "$rx_drop" "$d_rx_drop" "$C_RESET"
      fi
    fi
  fi

  sleep "$INTERVAL"
done
