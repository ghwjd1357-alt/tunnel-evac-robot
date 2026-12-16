#!/usr/bin/env bash
# stop.sh — 왕복·목표 주행을 전부 취소하고 무장을 푼다.  bash ~/demo/stop.sh   (젯슨)
#   🔴 사람이 위험하면 E-stop 이 먼저. 설명은 stop.py 머리말
source "$(dirname "$0")/env.sh"
python3 "$DEMO_DIR/stop.py"
