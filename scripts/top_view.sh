#!/usr/bin/env bash
HEIGHT="${1:-${TOP_VIEW_HEIGHT:-20}}"
for i in $(seq 1 60); do
  if gz service -l 2>/dev/null | grep -q "^/gui/move_to/pose$"; then
    sleep 3
    gz service -s /gui/move_to/pose --reqtype gz.msgs.GUICamera --reptype gz.msgs.Boolean \
      --timeout 3000 \
      --req "pose: {position: {x: 0, y: 0, z: $HEIGHT}, orientation: {w: 0.5, x: -0.5, y: 0.5, z: 0.5}}"
    exit 0
  fi
  sleep 2
done
echo "Не дочекався GUI Gazebo, камеру не переставлено"
exit 1
