#!/usr/bin/env bash
# map_save.sh — 만든 지도를 저장하고 파일 4개가 생겼는지 확인한다
#
#   bash ~/demo/map_save.sh          → ~/maps_demo/room.{posegraph,data,pgm,yaml}
#   MAP_NAME=hall bash ~/demo/map_save.sh   (다른 이름으로)
#
# 🔴 map_start.sh 창을 끄기 전에 해야 한다 — 지도는 끄는 순간 메모리에서 사라진다.
source "$(dirname "$0")/env.sh"
set -u
mkdir -p "$MAP_DIR"
base="$MAP_DIR/$MAP_NAME"
if ls "$base".* >/dev/null 2>&1; then
  old="$MAP_DIR/old_$(date +%H%M%S)"
  mkdir -p "$old" && mv "$base".* "$old"/
  echo "ℹ 있던 지도는 $old 로 옮겼다"
fi
echo "① 항법용 지도(posegraph) 저장..."
# 타입은 SerializePoseGraph 다 (SerializeMap 은 없는 타입 — REAL_ROBOT_VALUES §1-l-2)
timeout 30 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$base'}"
echo "② 그림 지도(pgm) 저장..."
timeout 30 ros2 run nav2_map_server map_saver_cli -f "$base" --ros-args -p save_map_timeout:=10.0
echo
ok=1
for ext in posegraph data pgm yaml; do
  if [ -s "$base.$ext" ]; then echo "🟢 $base.$ext  ($(du -h "$base.$ext" | cut -f1))"
  else echo "🔴 $base.$ext 없음"; ok=0; fi
done
if [ $ok = 1 ]; then
  echo "결과: 🟢 저장 완료. 이제 map_start.sh 창을 Ctrl+C 로 꺼도 된다"
  echo "      노트북 백업: scp -r hanhan@<젯슨IP>:~/maps_demo ~/robot_evidence/"
else
  echo "결과: 🔴 저장 실패 — map_start.sh 창을 끄지 말고 이 명령을 다시 실행"
  exit 1
fi
