#!/usr/bin/env bash
# check.sh — 상태 점검.  bash ~/demo/check.sh        한 번 점검 (6초)
#                         bash ~/demo/check.sh watch  5초마다 감시 (Ctrl+C 로 끝)
source "$(dirname "$0")/env.sh"
python3 "$DEMO_DIR/check.py" "${1:-once}"
