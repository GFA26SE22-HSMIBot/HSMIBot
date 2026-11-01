#!/usr/bin/env bash
# Simulation workstation lifecycle for Phase 4. Does not start REAL RRC or the Pi stack.
# MQTT uses the same v2 topics as Backend. Only one hsmibot-robot session may be online.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS="$ROOT/ros2_ws"
PID_FILE="${HSMIBOT_SIM_PID_FILE:-/tmp/hsmibot-sim-launch.pid}"
LOG_FILE="${HSMIBOT_SIM_LOG:-/tmp/hsmibot-sim-launch.log}"
PROCESS_LIST="$ROOT/ops/sim/sim_processes.py"

usage() {
  echo "usage: hsmibot-sim.sh check | start | stop | status" >&2
  echo "  HSMIBOT_FULL_CONFIG  regular FULL gateway JSON (enabled:true, TLS 8883, authority ≤24h)" >&2
  echo "  HSMIBOT_TELEMETRY_CONFIG  optional telemetry JSON for Web robot status" >&2
  echo "  HSMIBOT_SIM_MQTT_LOOPBACK=1  offline only; do not set with the VPS broker" >&2
  exit 2
}

die() { echo "hsmibot-sim: $*" >&2; exit 2; }

require_ros() {
  [[ -f /opt/ros/humble/setup.bash ]] || die "ROS 2 Humble is not installed"
  [[ -f "$WS/install/setup.bash" ]] || die "build ros2_ws first (colcon build --packages-select hsmibot_gazebo navigation robot_mqtt_gateway robot_agent)"
  # ROS setup scripts read optional AMENT_* variables.
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  # shellcheck disable=SC1091
  source "$WS/install/setup.bash"
  set -u
  export HSMIBOT_ROS_ROOT="$WS"
  export HSMIBOT_EXECUTION_MODE=simulation
  export PYTHONPATH="$WS/src/robot_mqtt_gateway:$WS/src/robot_agent:$WS/src/driver/controller:$WS/src/driver/ros_robot_controller${PYTHONPATH:+:$PYTHONPATH}"
}

config_path() {
  [[ "${HSMIBOT_SIM_MQTT_LOOPBACK:-}" == 1 ]] && return 0
  [[ -n "${HSMIBOT_FULL_CONFIG:-}" ]] || die "set HSMIBOT_FULL_CONFIG to the VPS FULL gateway JSON"
  [[ -f "$HSMIBOT_FULL_CONFIG" && ! -L "$HSMIBOT_FULL_CONFIG" ]] || die "HSMIBOT_FULL_CONFIG must be a regular file"
}

check() {
  config_path
  require_ros
  if [[ "${HSMIBOT_SIM_MQTT_LOOPBACK:-}" == 1 ]]; then
    echo "SIM_MQTT_LOOPBACK offline; Backend will not see this Gateway"
    return 0
  fi
  python3 -B -m robot_mqtt_gateway.full_runtime --config "$HSMIBOT_FULL_CONFIG" --check-config
  python3 - <<'PY'
import json, os, stat, sys
from pathlib import Path
path = Path(os.environ['HSMIBOT_FULL_CONFIG'])
info = path.stat()
if info.st_mode & 0o077:
    sys.exit('HSMIBOT_FULL_CONFIG must be mode 600')
cfg = json.loads(path.read_text())
if cfg.get('profile') != 'full_navigation':
    sys.exit('profile must be full_navigation')
if cfg.get('enabled') is not True:
    sys.exit('enabled must be true for Backend Missions')
if cfg.get('username') != 'hsmibot-robot' or cfg.get('client_id') != 'hsmibot-robot':
    sys.exit('SIM must use the existing robot MQTT principal; do not invent Gazebo topics')
for key in ('ca_file', 'password_file', 'authority_review_file', 'state_dir'):
    p = Path(cfg[key])
    if not p.is_absolute() or p.is_symlink():
        sys.exit(key + ' must be an absolute regular path')
print('SIM_MQTT_CONFIG_OK broker=%s:%s' % (cfg['broker_host'], cfg['broker_port']))
print('Stop the Pi FULL Gateway before start; the broker allows one hsmibot-robot session.')
PY
  if [[ -n "${HSMIBOT_TELEMETRY_CONFIG:-}" ]]; then
    python3 -B -m robot_mqtt_gateway.telemetry --config "$HSMIBOT_TELEMETRY_CONFIG" --check-config
  fi
}

running_pid() {
  [[ -f "$PID_FILE" ]] || return 1
  local pid
  pid="$(cat "$PID_FILE")"
  kill -0 "$pid" 2>/dev/null || return 1
  echo "$pid"
}

sim_pids() {
  python3 -B "$PROCESS_LIST"
}

require_clean() {
  local existing
  existing="$(sim_pids || true)"
  if [[ -n "$existing" ]]; then
    echo "$existing" >&2
    die "simulation processes already exist; run: ops/sim/hsmibot-sim.sh stop"
  fi
}

signal_group() {
  local sig="$1" pid="${2:-}"
  [[ -n "$pid" && "$pid" =~ ^[0-9]+$ ]] || return 0
  kill -0 "$pid" 2>/dev/null || return 0
  kill -s "$sig" -- "-$pid" 2>/dev/null || kill -s "$sig" -- "$pid" 2>/dev/null || true
}

signal_matches() {
  local sig="$1" line pid
  while IFS=$'\t' read -r pid _; do
    [[ -n "$pid" ]] || continue
    kill -s "$sig" -- "$pid" 2>/dev/null || true
  done < <(sim_pids || true)
}

wait_until_clear() {
  local _ 
  for _ in $(seq 1 "${1:-20}"); do
    if [[ -z "$(sim_pids || true)" ]]; then
      return 0
    fi
    sleep 0.5
  done
  return 1
}

start() {
  check
  if running_pid >/dev/null; then
    die "already running pid $(running_pid)"
  fi
  require_clean
  if [[ -e /tmp/hsmibot-mqtt-full-owner.lock ]] && ! flock -n /tmp/hsmibot-mqtt-full-owner.lock true 2>/dev/null; then
    die "FULL Gateway owner lock is held; another FULL process is running on this machine"
  fi
  export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-1}"
  export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-offscreen}"
  export HSMIBOT_GZ_HEADLESS="${HSMIBOT_GZ_HEADLESS:-1}"
  # Shared-memory DDS ports fail open_and_lock on this workstation and split
  # /clock away from the Gateway, so use_sim_time timers never run.
  export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
  # setsid makes this launch the session leader so stop can signal the group.
  setsid ros2 launch hsmibot_gazebo hsmibot_gz_full.launch.py </dev/null >"$LOG_FILE" 2>&1 &
  echo $! >"$PID_FILE"
  sleep 2
  if ! kill -0 "$(cat "$PID_FILE")" 2>/dev/null; then
    rm -f "$PID_FILE"
    die "launch exited during startup; see $LOG_FILE"
  fi
  echo "started pid $(cat "$PID_FILE") log=$LOG_FILE"
  echo "Wait until FULL_NAVIGATION graph_ready=True localization_ready=True mqtt_ready=True"
  echo "Then POST /api/missions and /start on Backend (WAIT duration_seconds=1)."
}

stop() {
  local pid=""
  if [[ -f "$PID_FILE" ]]; then
    pid="$(cat "$PID_FILE" 2>/dev/null || true)"
  fi
  signal_group TERM "$pid"
  signal_matches TERM
  wait_until_clear 20 || true
  signal_group KILL "$pid"
  signal_matches KILL
  sleep 0.5
  rm -f "$PID_FILE"
  local left
  left="$(sim_pids || true)"
  if [[ -n "$left" ]]; then
    echo "hsmibot-sim: processes still running after stop:" >&2
    echo "$left" >&2
    exit 2
  fi
  echo "stopped"
}

status() {
  if pid="$(running_pid)"; then
    echo "launch: RUNNING pid=$pid"
  else
    echo "launch: STOPPED"
  fi
  local procs
  procs="$(sim_pids || true)"
  if [[ -n "$procs" ]]; then
    echo "processes: DIRTY"
    echo "$procs"
  else
    echo "processes: CLEAN"
  fi
  if [[ -f "$LOG_FILE" ]]; then
    grep -E 'FULL_NAVIGATION|SIM_LOCALIZATION|FULL_NAVIGATION_BLOCKED|mqtt_ready' "$LOG_FILE" | tail -n 8 || true
  fi
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  case "${1:-}" in
    check) check ;;
    start) start ;;
    stop) stop ;;
    status) status ;;
    *) usage ;;
  esac
fi
