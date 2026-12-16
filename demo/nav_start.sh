#!/usr/bin/env bash
# nav_start.sh — 저장한 지도로 주행 스택을 켠다 (라이다 · agent · 위치추정 · Nav2)
#
#   bash ~/demo/nav_start.sh         기본 (미션 촬영 때 쓴 Nav2 설정)
#   bash ~/demo/nav_start.sh wide    사람을 못 피할 때 — 장애물 여유 반경 0.9 → 0.5 m  ← 시연은 이것
#   bash ~/demo/nav_start.sh wide fix   위 + 전체 지도 보정(±0.5 m) 시험용 — slam_fix.yaml 머리말
#
# 🔴 로봇을 지도 만들 때의 출발점(테이프)에, 같은 방향으로 놓고 켠다.
# 이 창은 그대로 둔다. 다 뜨면 다른 창에서: python3 ~/demo/demo_arm.py → bash ~/demo/check.sh watch
source "$(dirname "$0")/env.sh"
set -u
base="$MAP_DIR/$MAP_NAME"
for ext in posegraph data; do
  [ -s "$base.$ext" ] || { echo "🔴 지도 $base.$ext 가 없다 — map_save.sh 먼저"; exit 1; }
done
if pgrep -af "ros2[ ]launch tunnel_bringup" >/dev/null; then
  echo "🔴 이미 떠 있는 런치가 있다 — 먼저 그 창에서 Ctrl+C 로 끈다:"
  pgrep -af "ros2[ ]launch tunnel_bringup"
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
slam="$DEMO_DIR/slam_demo.yaml"
case "${2:-}" in
  "")  ;;
  fix) slam="$DEMO_DIR/slam_fix.yaml"; echo "🧪 시험 설정: 전체 지도 보정 ±0.5 m (이상하면 fix 를 빼고 다시 켠다)" ;;
  *)   echo "🔴 모르는 옵션: $2 (쓸 수 있는 것: fix)"; exit 2 ;;
esac
[ -s "$slam" ] || { echo "🔴 $slam 이 없다 — 노트북에서 파일을 다시 복사한다"; exit 1; }
echo "▶ 주행 스택 시작 — 지도 $base · Nav2 설정 $params · 위치추정 $(basename "$slam")"
echo "  끝까지 뜨는 데 1~2분. 마지막에 Nav2 준비 완료 문구가 보이면 된다"
# 위치추정 = 루프 닫기를 끈 시연용 설정 (12-15 복귀 중 1.8 m 점프 대책 — slam_demo.yaml 머리말)
exec ros2 launch tunnel_bringup real_bringup.launch.py map_file:="$base" nav2_params:="$params" \
  slam_params:="$slam"
# (12-15 시험: EKF 를 ekf_real_db(방향=IMU)로 바꿔도 왕복 원점 옆 오차가 같았다 → 원래 EKF 유지)
