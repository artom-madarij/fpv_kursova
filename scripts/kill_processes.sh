#!/usr/bin/env bash
export FORCE_STOP_SIM=1
source "$(dirname "${BASH_SOURCE[0]}")/common.sh"
trap - EXIT

echo "Зупиняю всі процеси"
cleanup
kill_matching -KILL "$MISSION_PATTERN"
echo "Готово"
