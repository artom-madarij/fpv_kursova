#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
source_env

FAILED=0
check() {
  local desc="$1"; shift
  if "$@"; then echo "PASS: $desc"; else echo "FAIL: $desc"; FAILED=1; fi
}
tf_available() {
  timeout 20 ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true \
    2>/dev/null | grep -m1 -q "Translation"
}

echo "T1: запускаю симуляцію"
start_sim

echo "T1: запускаю slam_toolbox і planner"
CFG="$(ros2 pkg prefix fpv_kursova)/share/fpv_kursova/config"
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$CFG/slam_toolbox.yaml" \
  use_sim_time:=true autostart:=true >"$LOG_DIR/t1_slam.log" 2>&1 &
ros2 run fpv_kursova planner --ros-args --params-file "$CFG/kursova_params.yaml" \
  -p use_sim_time:=true >"$LOG_DIR/t1_planner.log" 2>&1 &

check "тема /odometry" wait_for_topic /odometry 90
check "тема /scan" wait_for_topic /scan 60
check "тема /map" wait_for_topic /map 60
check "сервіс /plan_path" wait_for_service /plan_path 30
check "TF map -> base_link" tf_available

if [ "$FAILED" -eq 0 ]; then echo "T1: PASS"
else echo "T1: FAIL, логи в $LOG_DIR"; fi
exit "$FAILED"
