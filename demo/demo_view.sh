#!/usr/bin/env bash
# demo_view.sh — 노트북 시연 화면: 왼쪽 RViz(지도·라이다·경로) + 오른쪽 그래프(명령 vs 실측)
#
#   bash ~/demo/demo_view.sh       (노트북에서. 젯슨 스택이 떠 있어야 데이터가 온다)
#   끝낼 때는 이 창에서 Ctrl+C — 두 창이 같이 닫힌다.
#
# 화면 전환 — 그래프 창을 한 번 클릭한 뒤:
#   1  그래프만 화면 가득   (장면 3 스텝 응답·워치독 — 시작할 때 이 상태)
#   2  왼쪽 RViz + 오른쪽 그래프   (장면 4 사람 피하기)
#
# 그래프는 회차마다 ~/demo_runs/live_<시각>_<step|nav>.csv/.png 로 자동 저장된다.
source "$(dirname "$0")/env.sh"
set -u

if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
  echo "🔴 여기는 화면이 없다 (ssh 로 접속한 젯슨 창으로 보인다)."
  echo "   노트북에서 새 터미널을 열고 (ssh 하지 않은 창, 프롬프트가 minwoo@ 또는 팀원 이름) 다시 실행한다."
  exit 1
fi

# 화면 크기를 재서 RViz 를 왼쪽 절반에 놓는다 (그래프 창은 스스로 오른쪽 절반으로 간다)
# 지도 그림 = 저장해 둔 깨끗한 지도 (map_bg.py 머리말). 파일이 없거나 MAP_TOPIC=/map 이면 젯슨의 실시간 지도
MAP_TOPIC="${MAP_TOPIC:-/map_bg}"; [ -s "$DEMO_DIR/map_bg/room.pgm" ] || MAP_TOPIC=/map
read -r SW SH < <(python3 -c "import tkinter as t; r=t.Tk(); print(r.winfo_screenwidth(), r.winfo_screenheight()); r.destroy()")
cfg="$RUNS_DIR/.demo_view.rviz"
sed -e "s/__W__/$((SW / 2))/" -e "s/__H__/$((SH - 80))/" -e "s|__MAP__|$MAP_TOPIC|" -e "s/__X__/0/" -e "s/__Y__/0/" -e "s/__S__/$(((SH - 80) / 12))/" \
  "$DEMO_DIR/demo.rviz" > "$cfg"

echo "▶ 젯슨 토픽이 보이는지 확인 (5초)..."
if timeout 5 ros2 topic list 2>/dev/null | grep -qx "/odom"; then
  echo "🟢 /odom 이 보인다"
else
  echo "🔴 젯슨 토픽이 안 보인다 — 같은 핫스팟인가? 안 되면 양쪽에서 bash ~/demo/peers.sh <젯슨IP> <노트북IP>"
  echo "   (그래도 창은 띄운다. 연결되면 자동으로 그려진다)"
fi

pids=()
cleanup() { kill "${pids[@]}" 2>/dev/null; wait 2>/dev/null; }
trap cleanup EXIT INT TERM
if [ "$MAP_TOPIC" = "/map_bg" ]; then python3 "$DEMO_DIR/map_bg.py" & pids+=($!); fi
rviz2 -d "$cfg" > "$RUNS_DIR/.rviz.log" 2>&1 &
pids+=($!)
python3 "$DEMO_DIR/live_plot.py" "$@" &
pids+=($!)
echo "▶ 화면을 띄웠다 — 그래프 창 클릭 후 [1] 그래프만 · [2] RViz 와 나눠 보기 · 끝내려면 이 창에서 Ctrl+C"
wait
