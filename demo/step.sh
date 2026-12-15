#!/usr/bin/env bash
# step.sh — 장면 3: 0.20 m/s 로 약 3 m(15초) 곧게 달리고 스스로 명령을 끊는다 → 워치독 정지
#   bash ~/demo/step.sh          (15초 ≈ 3 m)
#   bash ~/demo/step.sh 5        (5초 ≈ 1 m)
# 🔴 로봇 앞 3.5 m 를 비운다 · E-stop 담당 대기. 무장 안 돼 있으면 스스로 무장한다.
source "$(dirname "$0")/env.sh"
python3 -u "$DEMO_DIR/demo_arm.py" go 0.20 "${1:-15}"
