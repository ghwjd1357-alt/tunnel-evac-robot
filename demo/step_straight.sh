#!/usr/bin/env bash
# step_straight.sh — step.sh 와 같지만 자이로로 방향을 잡으며 곧게 간다 (12-17 · 왼쪽으로 휘는 것 보정)
#   bash ~/demo/step_straight.sh          (15초 ≈ 3 m)
#   bash ~/demo/step_straight.sh 5        (5초 ≈ 1 m)
# 주행 스택(nav_start.sh)이 떠 있어야 한다. 펌웨어는 그대로다. 이상하면 step.sh 를 쓴다.
# 🔴 로봇 앞 3.5 m 를 비운다 · E-stop 담당 대기. 무장 안 돼 있으면 스스로 무장한다.
source "$(dirname "$0")/env.sh"
python3 -u "$DEMO_DIR/demo_arm.py" go 0.20 "${1:-15}" --hold
