#!/usr/bin/env bash
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
source_env
TIMEOUT="${1:-420}"
MARGINS=(0.6 0.7 0.8)
declare -A STATUS
FAILED=0

for m in "${MARGINS[@]}"; do
  echo "T5: safe_margin=$m"
  if run_mission_once t5 "$m" "$RESULTS_ROOT/t5" "$TIMEOUT" "t5_$m"; then STATUS[$m]=PASS
  else STATUS[$m]=FAIL; FAILED=1; fi
  cleanup
  sleep 5
done

echo "T5:"
for m in "${MARGINS[@]}"; do echo "  safe_margin=$m: ${STATUS[$m]}"; done
exit "$FAILED"
