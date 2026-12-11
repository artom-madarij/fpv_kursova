#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
source_env
SAFE_MARGIN="${1:-0.7}"
TIMEOUT="${2:-420}"

echo "T2: політ без перешкод, safe_margin=$SAFE_MARGIN"
if run_mission_once t2 "$SAFE_MARGIN" "$RESULTS_ROOT/t2" "$TIMEOUT"; then echo "T2: PASS"
else echo "T2: FAIL"; exit 1; fi
