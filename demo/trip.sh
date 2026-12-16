#!/usr/bin/env bash
# trip.sh — 장면 4: ② 옆 복도 중앙까지 가서 반 바퀴 → 출발점으로 돌아온다 (중간 사람은 피해 간다)
#
#   bash ~/demo/trip.sh        실행. 🔴 실패하면 **같은 명령을 다시 치면 끊긴 구간부터 이어서** 한다
#   bash ~/demo/trip.sh new    처음부터 (② 가기부터) 다시
#
# 구간마다 실패하면 3초 뒤 한 번 자동으로 다시 시도한다. 그래도 안 되면 멈추고 안내한다.
# 진행 상태 = ~/demo_runs/trip_state (at2 = ② 도착함 · home = 왕복 끝)
source "$(dirname "$0")/env.sh"
state="$RUNS_DIR/trip_state"
[ "${1:-}" = "new" ] && rm -f "$state"
# 10분 넘은 기록은 지난 회차 것이다 (12-15 왕복 도중 노트북이 꺼져 at2 가 남을 수 있었다) → 처음부터
[ -n "$(find "$state" -mmin +10 2>/dev/null)" ] && { echo "ℹ 오래된 진행 기록은 무시하고 처음부터 간다"; rm -f "$state"; }
[ "$(cat "$state" 2>/dev/null)" = "home" ] && rm -f "$state"     # 지난 왕복이 끝났으면 새로 시작

leg() {   # $1 = 지점 이름 · $2 = 성공하면 남길 상태
  for try in 1 2; do
    echo "▶ $1 로 출발 (${try}번째)"
    if PYTHONUNBUFFERED=1 bash "$DEMO_DIR/goal_to.sh" "$1"; then
      echo "$2" > "$state"; return 0
    fi
    [ $try = 1 ] && { echo "⚠ $1 실패 — 3초 뒤 다시 시도"; sleep 3; }
  done
  echo "🔴 $1 구간 실패. 길을 비우고 **bash ~/demo/trip.sh** 를 다시 치면 여기서부터 이어서 간다"
  return 1
}

if [ "$(cat "$state" 2>/dev/null)" != "at2" ]; then
  leg 2 at2 || exit 1
else
  echo "ℹ 지난번에 ② 까지는 갔다 — 출발점 복귀부터 이어서 한다"
fi
leg home home || exit 1
echo "✅ 왕복 끝 — 출발점 도착"
