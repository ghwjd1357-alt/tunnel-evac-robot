#!/usr/bin/env bash
# goal.sh — 로봇 정면 N m 앞으로 Nav2 목표를 보낸다. 주행 동안 자동으로 녹화(bag)한다.
#
#   bash ~/demo/goal.sh 3          정면 3 m
#   bash ~/demo/goal.sh 3 0.5      정면 3 m · 왼쪽 0.5 m
#
# 🔴 무장(z=2)돼 있어야 움직인다. 보내기 전에 로봇 앞에 사람이 없는지 본다.
# ⚠ 첫 목표가 무시될 때가 있다(한이음 예약 76) — 안 움직이면 같은 명령을 한 번 더.
# 녹화 = ~/demo_runs/nav_<시각>/  → 노트북에서 bash ~/demo/replay.sh nav 로 다시 보여 준다
source "$(dirname "$0")/env.sh"
set -u
dist="${1:-3.0}"
left="${2:-0.0}"
out="$RUNS_DIR/nav_$(date +%H%M%S)"
topics="/scan /odom /cmd_vel /plan /tf /tf_static /map /robot_description \
/local_costmap/published_footprint /drive/diag /drive/enabled /estop/state"
ros2 bag record -o "$out" $topics > "$out.log" 2>&1 &
bag=$!
stop_bag() {
  kill -INT "$bag" 2>/dev/null
  wait "$bag" 2>/dev/null
  echo "💾 녹화 저장: $out"
}
trap stop_bag EXIT
sleep 2   # 녹화가 토픽을 다 붙잡을 시간
python3 "$DEMO_DIR/goal_ahead.py" "$dist" --left "$left"
rc=$?
sleep 2   # 멈춘 뒤 모습까지 남긴다
exit $rc
