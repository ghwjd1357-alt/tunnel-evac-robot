#!/usr/bin/env bash
# map_start.sh — 지도 만들기 시작 (라이다 · Teensy 연결(agent) · SLAM 지도 모드가 한꺼번에 뜬다)
#
#   bash ~/demo/map_start.sh
#
# 이 창은 그대로 둔다. 다른 창에서:
#   python3 ~/demo/demo_arm.py                                   (무장)
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.5
# 천천히 돌고 출발점으로 돌아온 뒤 → bash ~/demo/map_save.sh  (🔴 이 창을 끄기 전에!)
source "$(dirname "$0")/env.sh"
set -u
if pgrep -af "ros2[ ]launch tunnel_bringup" >/dev/null; then
  echo "🔴 이미 떠 있는 런치가 있다 — 먼저 그 창에서 Ctrl+C 로 끈다:"
  pgrep -af "ros2[ ]launch tunnel_bringup"
  exit 1
fi
if pgrep -af "micro_ros_agent[ ]" >/dev/null; then
  echo "🔴 따로 띄운 agent 가 있다 — 그 창을 Ctrl+C 로 끈다 (런치가 agent 를 직접 띄운다)"
  exit 1
fi
echo "▶ 지도 모드 시작. 출발점 바닥에 테이프로 위치·방향을 표시했나? (내일 이 자리가 원점이다)"
exec ros2 launch tunnel_bringup real_mapping.launch.py
