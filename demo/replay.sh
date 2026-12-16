#!/usr/bin/env bash
# replay.sh — 저장된 회차를 다시 보여 준다 (노트북에서)
#
#   bash ~/demo/replay.sh step [번호]   스텝 응답 그래프 다시 (번호 없으면 마지막 회차)
#   bash ~/demo/replay.sh nav  [번호]   장애물 주행 다시 — RViz + 그래프가 실시간 때처럼 움직인다
#   bash ~/demo/replay.sh list          저장된 회차 목록 (번호 확인용)
#   bash ~/demo/replay.sh fetch         젯슨의 기록을 노트북으로 가져온다 (비밀번호 1번)
#
# 그래프 회차는 노트북이 실시간으로 받은 것(live_*)이 기본이다. 핫스팟이 끊겨 노트북에 없으면
# 젯슨이 직접 남긴 것(step_*, fetch 로 가져옴)을 쓴다. 주행 bag(nav_*)은 젯슨에만 있으므로 fetch 가 필요하다.
source "$(dirname "$0")/env.sh"
set -u
source "$DEMO_DIR/host.conf"
JDIR="$RUNS_DIR/jetson"
mkdir -p "$JDIR"

steps() { ls -1t "$RUNS_DIR"/live_*_step.csv "$JDIR"/step_*.csv 2>/dev/null; }
navs()  { ls -1dt "$JDIR"/nav_*/ 2>/dev/null; }
pick()  { local n="${1:-1}"; sed -n "${n}p"; }

fetch() {
  echo "▶ $JETSON 에서 ~/demo_runs 를 가져온다..."
  scp -r "$JETSON:~/demo_runs/." "$JDIR/" && echo "🟢 가져옴 → $JDIR"
}

case "${1:-}" in
  list)
    echo "── 스텝 응답 (최신이 1번) ──"; steps | nl
    echo "── 장애물 주행 bag (최신이 1번) ──"; navs | nl
    ;;
  fetch) fetch ;;
  step)
    f="$(steps | pick "${2:-1}")"
    [ -n "$f" ] || { echo "🔴 저장된 스텝 회차가 없다 (bash ~/demo/replay.sh fetch 로 젯슨 것을 가져온다)"; exit 1; }
    echo "▶ 다시 보기: $f"
    python3 "$DEMO_DIR/live_plot.py" --replay "$f"
    ;;
  nav)
    [ -n "$(navs)" ] || fetch
    d="$(navs | pick "${2:-1}")"
    [ -n "$d" ] || { echo "🔴 주행 기록이 없다"; exit 1; }
    echo "▶ 다시 보기: $d"
    # 실시간 스택과 섞이지 않게 따로 떨어진 ROS 도메인에서 재생한다
    export ROS_DOMAIN_ID=77
    unset FASTRTPS_DEFAULT_PROFILES_FILE
    # 지도 그림 = 저장해 둔 깨끗한 지도 (map_bg.py 머리말). 파일이 없거나 MAP_TOPIC=/map 이면 젯슨의 실시간 지도
    MAP_TOPIC="${MAP_TOPIC:-/map_bg}"; [ -s "$DEMO_DIR/map_bg/room.pgm" ] || MAP_TOPIC=/map
    read -r SW SH < <(python3 -c "import tkinter as t; r=t.Tk(); print(r.winfo_screenwidth(), r.winfo_screenheight()); r.destroy()")
    cfg="$RUNS_DIR/.replay.rviz"
    sed -e "s/__W__/$((SW / 2))/" -e "s/__H__/$((SH - 80))/" -e "s|__MAP__|$MAP_TOPIC|" -e "s/__X__/0/" -e "s/__Y__/0/" -e "s/__S__/$(((SH - 80) / 12))/" \
      "$DEMO_DIR/demo.rviz" > "$cfg"
    pids=()
    cleanup() { kill "${pids[@]}" 2>/dev/null; wait 2>/dev/null; }
    trap cleanup EXIT INT TERM
    if [ "$MAP_TOPIC" = "/map_bg" ]; then python3 "$DEMO_DIR/map_bg.py" & pids+=($!); fi
    rviz2 -d "$cfg" --ros-args -p use_sim_time:=true > "$RUNS_DIR/.rviz_replay.log" 2>&1 &
    pids+=($!)
    python3 "$DEMO_DIR/live_plot.py" --no-save --view half &
    pids+=($!)
    sleep 4   # 창이 뜨고 구독이 붙을 시간
    ros2 bag play "$d" --clock
    echo "▶ 재생 끝. 창을 닫으려면 Ctrl+C"
    wait
    ;;
  *) sed -n '2,11p' "$0"; exit 2 ;;
esac
