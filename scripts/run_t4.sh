#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
source_env
OBS_X="${1:--7.55}"
OBS_Y="${2:-5.87}"
AHEAD="${3:-3.0}"
WP="${4:-5}"
SAFE_MARGIN="${5:-0.7}"
TIMEOUT="${6:-480}"
RESULTS="$RESULTS_ROOT/t4"
MISSION_LOG="$LOG_DIR/t4_mission.log"

echo "T4: запускаю симуляцію"
start_sim
wait_for_topic /odometry 90 || exit 1
wait_for_topic /scan 60 || exit 1

echo "T4: запускаю місію, safe_margin=$SAFE_MARGIN"
launch_mission t4 "$SAFE_MARGIN" "$RESULTS" "$MISSION_LOG"

echo "T4: перешкода з'явиться в ($OBS_X, $OBS_Y), коли дрон на шляху до P$WP підлетить на $AHEAD м"
python3 "$PKG/scripts/t4_obstacle.py" "$OBS_X" "$OBS_Y" --distance "$AHEAD" --wp "$WP" \
  --timeout "$TIMEOUT" 2>&1 | tee -a "$LOG_DIR/t4_obstacle.log" | grep -E "SPAWNED|FAIL"
[ "${PIPESTATUS[0]}" -eq 0 ] || { echo "FAIL: перешкоду не створено, див. $LOG_DIR/t4_obstacle.log"; exit 1; }

wait_summary "$RESULTS" "$TIMEOUT" || { echo "FAIL: немає summary.csv, див. $MISSION_LOG"; exit 1; }
show_summary
EVENTS="$(dirname "$SUMMARY")/events.csv"
AFTER="$(sed -n '/obstacle_spawned/,$p' "$EVENTS")"
if csv_field success 1 && echo "$AFTER" | grep -q obstacle_on_path && echo "$AFTER" | grep -q replan; then
  echo "T4: PASS"
else
  echo "T4: FAIL"; exit 1
fi
