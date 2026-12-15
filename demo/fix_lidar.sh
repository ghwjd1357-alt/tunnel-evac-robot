#!/usr/bin/env bash
# fix_lidar.sh — 라이다만 다시 켠다 (스택 · 위치추정 · Nav2 는 살려 둔 채, 약 5초)
#   check.sh watch 에 '라이다 멈춤'이 뜨면 쓴다.  bash ~/demo/fix_lidar.sh
# 근거 = src/tunnel_bringup/config/lidar_standalone.yaml 머리말 (08-23 신설 절차)
source "$(dirname "$0")/env.sh"
pkill -f "sllidar[_]node" && echo "ℹ 멈춘 라이다 노드를 껐다"
sleep 1
setsid nohup ros2 run sllidar_ros2 sllidar_node --ros-args --params-file \
  "$HOME/ros2_ws/src/tunnel_bringup/config/lidar_standalone.yaml" \
  > "$RUNS_DIR/lidar_restart_$(date +%H%M%S).log" 2>&1 < /dev/null &
echo "▶ 라이다 다시 켜는 중... 5초 뒤 확인"
sleep 5
python3 "$DEMO_DIR/check.py" | grep -E "scan|결과"
