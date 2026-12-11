#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
source_env
STATIC_X="${1:--6.45}"
STATIC_Y="${2:-5.2}"
DYN_X="${3:--7.55}"
DYN_Y="${4:-5.87}"
AHEAD="${5:-3.0}"
WP="${6:-5}"
SAFE_MARGIN="${7:-0.7}"
TIMEOUT="${8:-480}"
RESULTS="$RESULTS_ROOT/t6"
MISSION_LOG="$LOG_DIR/t6_mission.log"

echo "T6: запускаю симуляцію"
start_sim
wait_for_topic /odometry 90 || exit 1
wait_for_topic /scan 60 || exit 1

echo "T6: ставлю статичну перешкоду в ($STATIC_X, $STATIC_Y)"
ros2 run fpv_kursova spawn_obstacle "$STATIC_X" "$STATIC_Y" --name static_obstacle \
  || { echo "FAIL: не вдалося поставити статичну перешкоду"; exit 1; }
sleep 3

echo "T6: запускаю місію, safe_margin=$SAFE_MARGIN"
launch_mission t6 "$SAFE_MARGIN" "$RESULTS" "$MISSION_LOG"

echo "T6: динамічна перешкода з'явиться в ($DYN_X, $DYN_Y), коли дрон на шляху до P$WP підлетить на $AHEAD м"
python3 "$PKG/scripts/t4_obstacle.py" "$DYN_X" "$DYN_Y" --distance "$AHEAD" --wp "$WP" \
  --timeout "$TIMEOUT" 2>&1 | tee -a "$LOG_DIR/t6_obstacle.log" | grep -E "SPAWNED|FAIL"
[ "${PIPESTATUS[0]}" -eq 0 ] || { echo "FAIL: динамічну перешкоду не створено, див. $LOG_DIR/t6_obstacle.log"; exit 1; }

wait_summary "$RESULTS" "$TIMEOUT" || { echo "FAIL: немає summary.csv, див. $MISSION_LOG"; exit 1; }
show_summary
EVENTS="$(dirname "$SUMMARY")/events.csv"
AFTER="$(sed -n '/obstacle_spawned/,$p' "$EVENTS")"
if csv_field success 1 && echo "$AFTER" | grep -q obstacle_on_path && echo "$AFTER" | grep -q replan; then
  echo "T6: PASS"
else
  echo "T6: FAIL"; exit 1
fi
