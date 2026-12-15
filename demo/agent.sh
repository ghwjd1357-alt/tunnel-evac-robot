#!/usr/bin/env bash
# agent.sh — Teensy 연결(agent)만 따로 띄운다 (정비실 확인용. map_start/nav_start 는 agent 를 직접 띄운다)
# 🔴 뜬 다음 Teensy 전원을 껐다 켜야 붙는다 (펌웨어에 재연결이 없다)
source "$(dirname "$0")/env.sh"
exec ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/teensy_drive -b 115200
