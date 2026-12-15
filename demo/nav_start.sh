#!/usr/bin/env bash
# nav_start.sh — 저장한 지도로 주행 스택을 켠다 (라이다 · agent · 위치추정 · Nav2)
#
#   bash ~/demo/nav_start.sh         기본 (미션 촬영 때 쓴 Nav2 설정)
#   bash ~/demo/nav_start.sh wide    사람을 못 피할 때 — 장애물 여유 반경 0.9 → 0.5 m
#
# 🔴 로봇을 지도 만들 때의 출발점(테이프)에, 같은 방향으로 놓고 켠다.
# 이 창은 그대로 둔다. 다 뜨면 다른 창에서: python3 ~/demo/demo_arm.py → bash ~/demo/check.sh watch
source "$(dirname "$0")/env.sh"
set -u
base="$MAP_DIR/$MAP_NAME"
for ext in posegraph data; do
  [ -s "$base.$ext" ] || { echo "🔴 지도 $base.$ext 가 없다 — map_save.sh 먼저"; exit 1; }
done
if pgrep -af "ros2[ ]launch" >/dev/null; then
  echo "🔴 이미 떠 있는 런치가 있다 — 먼저 그 창에서 Ctrl+C 로 끈다:"
  pgrep -af "ros2[ ]launch"
  exit 1
fi
if pgrep -af "micro_ros_agent[ ]" >/dev/null; then
  echo "🔴 따로 띄운 agent 가 있다 — 그 창을 Ctrl+C 로 끈다 (런치가 agent 를 직접 띄운다)"
  exit 1
fi
params="nav2_params_real_db.yaml"
if [ "${1:-}" = "wide" ]; then
  params="$DEMO_DIR/nav2_wide.yaml"     # 절대 경로를 주면 런치가 그대로 쓴다
  echo "ℹ 예비 설정(여유 반경 0.5 m)으로 켠다"
fi
echo "▶ 주행 스택 시작 — 지도 $base · Nav2 설정 $params"
echo "  끝까지 뜨는 데 1~2분. 마지막에 Nav2 준비 완료 문구가 보이면 된다"
exec ros2 launch tunnel_bringup real_bringup.launch.py map_file:="$base" nav2_params:="$params"
