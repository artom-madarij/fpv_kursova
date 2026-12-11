#!/usr/bin/env bash
set -u
PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="${WS:-$(cd "$PKG/../.." && pwd)}"
ARDU_WS="${ARDU_WS:-$HOME/ardu_ws}"
RESULTS_ROOT="$PKG/results"
LOG_DIR="${LOG_DIR:-$RESULTS_ROOT/logs}"
mkdir -p "$LOG_DIR"

source_env() {
  set +u
  source /opt/ros/humble/setup.bash
  source "$ARDU_WS/install/setup.bash"
  source "$WS/install/setup.bash"
  set -u
  export GZ_VERSION=harmonic
  [ "${SIM_SOFTWARE_GL:-1}" = "1" ] && export LIBGL_ALWAYS_SOFTWARE=1
  return 0
}

new_start_mark() {
  local mark="$LOG_DIR/.mission_start"
  touch "$mark"
  sleep 1
  echo "$mark"
}

SIM_STARTED=0
SIM_PID=""

topic_has_data() {
  timeout "${2:-3}" ros2 topic echo --once "$1" >/dev/null 2>&1
}

start_sim() {
  if topic_has_data /odometry 3 && topic_has_data /scan 3; then
    echo "Симуляція вже запущена"
    return 0
  fi
  local gui=false
  [ "${SIM_GUI:-0}" = "1" ] && gui=true
  ros2 launch ardupilot_gz_bringup iris_maze.launch.py use_gz_sim_gui:="$gui" rviz:="$gui" \
    >"$LOG_DIR/sim.log" 2>&1 &
  SIM_PID=$!
  SIM_STARTED=1
  if [ "$gui" = "true" ]; then
    "$PKG/scripts/top_view.sh" >>"$LOG_DIR/sim.log" 2>&1 &
  fi
}

wait_for_topic() {
  local start
  start=$(date +%s)
  until topic_has_data "$1" 3; do
    if [ $(( $(date +%s) - start )) -ge "${2:-60}" ]; then
      echo "TIMEOUT: немає даних у темі $1"
      return 1
    fi
  done
}

wait_for_service() {
  local t=0
  until ros2 service list 2>/dev/null | grep -qx "$1"; do
    sleep 1; t=$((t + 1))
    [ "$t" -ge "${2:-60}" ] && { echo "TIMEOUT: сервіс $1"; return 1; }
  done
}

launch_mission() {
  mkdir -p "$3"
  : >"$4"
  START_MARK="$(new_start_mark)"
  ros2 launch fpv_kursova mission.launch.py safe_margin:="$2" scenario:="$1" results_dir:="$3" \
    >"$4" 2>&1 &
  MISSION_PID=$!
  MISSION_START=$(date +%s)
}

wait_summary() {
  SUMMARY=""
  while [ $(( $(date +%s) - MISSION_START )) -lt "$2" ]; do
    SUMMARY=$(find "$1" -name summary.csv -newer "$START_MARK" 2>/dev/null | head -n 1)
    [ -n "$SUMMARY" ] && return 0
    kill -0 "$MISSION_PID" 2>/dev/null || break
    sleep 2
  done
  return 1
}

parent_pids() {
  local p=$$
  while [ -n "$p" ] && [ "$p" -gt 1 ]; do
    echo "$p"
    p=$(ps -o ppid= -p "$p" 2>/dev/null | tr -d ' ')
  done
}

kill_matching() {
  local protected pid
  protected=" $(parent_pids | tr '\n' ' ') "
  for pid in $(pgrep -f "$2" 2>/dev/null); do
    case "$protected" in *" $pid "*) continue ;; esac
    case "$(ps -o comm= -p "$pid" 2>/dev/null)" in bash|sh|dash|zsh|timeout) continue ;; esac
    kill "$1" "$pid" 2>/dev/null
  done
}

SIM_PATTERN="ros2 launch ardupilot_gz_bringup|gz sim|sim_vehicle.py|arducopter|mavproxy|micro_ros_agent|parameter_bridge|robot_state_publisher|topic_tools/relay|rviz2"
MISSION_PATTERN="ros2 launch fpv_kursova|ros2 launch slam_toolbox|lib/fpv_kursova/(planner|flight_target|flight_test|mock_map)|async_slam_toolbox_node"

cleanup() {
  kill_matching -TERM "$MISSION_PATTERN"
  if [ "$SIM_STARTED" = "1" ] || [ "${FORCE_STOP_SIM:-0}" = "1" ]; then
    kill_matching -TERM "$SIM_PATTERN"
    local i
    for i in $(seq 10); do
      pgrep -f "$SIM_PATTERN" >/dev/null 2>&1 || break
      sleep 1
    done
    kill_matching -KILL "$SIM_PATTERN"
  fi
}

run_mission_once() {
  local tag="${5:-$1}"
  start_sim
  wait_for_topic /odometry 90 || return 1
  wait_for_topic /scan 60 || return 1
  launch_mission "$1" "$2" "$3" "$LOG_DIR/${tag}_mission.log"
  wait_summary "$3" "${4:-420}" || { echo "FAIL: $tag: summary.csv не створено"; return 1; }
  show_summary
  csv_field success 1
}

show_summary() {
  python3 - "$SUMMARY" <<'PY'
import csv, sys
r = next(csv.DictReader(open(sys.argv[1], encoding="utf-8")))
errs = [r[f"wp{i}_err_m"] for i in range(1, 6) if r.get(f"wp{i}_err_m")]
print("success:", r["success"])
print("час місії:", r["mission_time_s"], "с")
print("пройдено:", r["actual_distance_m"], "м")
print("перебудов:", r["replan_count"])
print("мін. відстань:", r["min_obstacle_dist_m"] or "-", "м")
print("похибки точок:", " ".join(errs) or "-")
PY
  echo "файл: $SUMMARY"
}

csv_field() {
  python3 -c "import csv,sys; r=next(csv.DictReader(open(sys.argv[1]))); sys.exit(r[sys.argv[2]]!=sys.argv[3])" \
    "$SUMMARY" "$1" "$2"
}

trap cleanup EXIT
