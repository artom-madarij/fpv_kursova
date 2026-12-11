#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
source_env
OBS_X="${1:--6.45}"
OBS_Y="${2:-5.2}"
SAFE_MARGIN="${3:-0.7}"
TIMEOUT="${4:-420}"
RESULTS="$RESULTS_ROOT/t3"

echo "T3: запускаю симуляцію"
start_sim
wait_for_topic /odometry 90 || exit 1
wait_for_topic /scan 60 || exit 1

echo "T3: ставлю перешкоду в ($OBS_X, $OBS_Y)"
ros2 run fpv_kursova spawn_obstacle "$OBS_X" "$OBS_Y" || { echo "FAIL: не вдалося поставити перешкоду"; exit 1; }
sleep 3

echo "T3: запускаю місію, safe_margin=$SAFE_MARGIN"
launch_mission t3 "$SAFE_MARGIN" "$RESULTS" "$LOG_DIR/t3_mission.log"
wait_summary "$RESULTS" "$TIMEOUT" || { echo "FAIL: немає summary.csv, див. $LOG_DIR/t3_mission.log"; exit 1; }
show_summary
if csv_field success 1; then echo "T3: PASS"
else echo "T3: FAIL"; exit 1; fi
