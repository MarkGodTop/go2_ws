#!/usr/bin/env bash
# Standalone on-demand launcher for the Go2 EDU lightweight Web monitor & control console.
# Does not interrupt running mapping or navigation stacks when started or stopped.
#
# Usage:
#   ./scripts/4_start_web_monitor.sh               # start on default port 8766
#   ./scripts/4_start_web_monitor.sh 9000          # start on port 9000
#   ./scripts/4_start_web_monitor.sh start 9000    # start on port 9000
#   ./scripts/4_start_web_monitor.sh stop          # stop only web_monitor_server
#   ./scripts/4_start_web_monitor.sh status        # show running status & URLs
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
LOG_DIR="${WS_ROOT}/logs"
PID_FILE="${LOG_DIR}/web_monitor.pid"
PORT_FILE="${LOG_DIR}/web_monitor.port"

ACTION="start"
PORT="8766"

if [ "$#" -ge 1 ]; then
  case "$1" in
    start|stop|status)
      ACTION="$1"
      shift
      if [ "${ACTION}" = "start" ] && [ "$#" -ge 1 ]; then
        PORT="$1"
        shift
      fi
      ;;
    [0-9]*)
      ACTION="start"
      PORT="$1"
      shift
      ;;
    -h|--help)
      echo "Usage: $0 [start [port] | <port> | stop | status]"
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown argument: $1" >&2
      echo "Usage: $0 [start [port] | <port> | stop | status]" >&2
      exit 1
      ;;
  esac
fi

print_access_urls() {
  local port="$1"
  local ips=""
  if command -v hostname >/dev/null 2>&1; then
    ips="$(hostname -I 2>/dev/null || true)"
  fi
  local printed=0
  for ip in ${ips}; do
    if [[ "${ip}" != 127.* ]] && [[ "${ip}" != *:* ]]; then
      echo "     Open URL:  http://${ip}:${port}"
      printed=1
    fi
  done
  if [ "${printed}" -eq 0 ]; then
    echo "     Open URL:  http://<EDU_WIFI_IP>:${port}"
  fi
}

is_running() {
  if [ -f "${PID_FILE}" ]; then
    local pid
    pid="$(cat "${PID_FILE}" 2>/dev/null || true)"
    if [ -n "${pid}" ] && kill -0 "${pid}" 2>/dev/null; then
      return 0
    fi
  fi
  return 1
}

if [ "${ACTION}" = "status" ]; then
  if is_running; then
    PID="$(cat "${PID_FILE}")"
    ACTIVE_PORT="$(cat "${PORT_FILE}" 2>/dev/null || echo 8766)"
    echo "[RUNNING] web_monitor_server is running (PID: ${PID}, Port: ${ACTIVE_PORT})"
    print_access_urls "${ACTIVE_PORT}"
  else
    echo "[STOPPED] web_monitor_server is not running."
  fi
  exit 0
fi

if [ "${ACTION}" = "stop" ]; then
  if is_running; then
    PID="$(cat "${PID_FILE}")"
    echo "[INFO] Stopping web_monitor_server (PID: ${PID})..."
    pkill -INT -P "${PID}" 2>/dev/null || true
    kill -INT "${PID}" 2>/dev/null || true

    for _ in 1 2 3 4 5; do
      if ! kill -0 "${PID}" 2>/dev/null; then
        break
      fi
      sleep 0.3
    done

    if kill -0 "${PID}" 2>/dev/null; then
      pkill -TERM -P "${PID}" 2>/dev/null || true
      kill -TERM "${PID}" 2>/dev/null || true
      sleep 0.3
    fi

    if kill -0 "${PID}" 2>/dev/null; then
      pkill -KILL -P "${PID}" 2>/dev/null || true
      kill -KILL "${PID}" 2>/dev/null || true
    fi
  fi
  pkill -INT -f "web_monitor_server" 2>/dev/null || true
  rm -f "${PID_FILE}" "${PORT_FILE}"
  echo "[OK] web_monitor_server stopped (mapping/navigation stack untouched)."
  exit 0
fi

# ACTION == start
if ! [[ "${PORT}" =~ ^[0-9]+$ ]] || [ "${PORT}" -lt 1 ] || [ "${PORT}" -gt 65535 ]; then
  echo "[ERROR] Invalid port: ${PORT}" >&2
  exit 1
fi

mkdir -p "${LOG_DIR}"
if is_running; then
  PID="$(cat "${PID_FILE}")"
  ACTIVE_PORT="$(cat "${PORT_FILE}" 2>/dev/null || echo "${PORT}")"
  echo "[ERROR] web_monitor_server already running (PID: ${PID}, Port: ${ACTIVE_PORT})." >&2
  echo "        Run ./scripts/4_start_web_monitor.sh stop first." >&2
  exit 1
fi

# shellcheck disable=SC1091
source "${SCRIPT_DIR}/env_foxy_cyclonedds.sh"

TS="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="${LOG_DIR}/web_monitor_${TS}.log"

nohup ros2 run go2_patrol_custom web_monitor_server \
  --ros-args -p "host:=0.0.0.0" -p "port:=${PORT}" "$@" \
  >"${LOG_FILE}" 2>&1 &
PID=$!
echo "${PID}" >"${PID_FILE}"
echo "${PORT}" >"${PORT_FILE}"

echo "[OK] Go2 EDU Web monitor started in background (PID: ${PID}, Port: ${PORT})"
print_access_urls "${PORT}"
echo "     Log:       ${LOG_FILE}"
echo "     Tail log:  tail -f ${LOG_FILE}"
echo "     Status:    ./scripts/4_start_web_monitor.sh status"
echo "     Stop web:  ./scripts/4_start_web_monitor.sh stop"
