#!/usr/bin/env python3
"""주행 전체 취소 — 왕복 스크립트 끄기 + Nav2 목표 모두 취소 + 무장 해제 (보통 stop.sh 로 부른다).

🔴 사람이 위험하면 이것보다 **E-stop 이 먼저다.** 이건 켜지는 데 1~2초 걸리고 무선이 끊기면 안 된다.

왜 필요한가
    - goal·trip 은 Ctrl+C 로 빠져도 Nav2 가 목표를 계속 쥐고 있어 로봇이 계속 간다.
    - trip.sh 는 실패하면 3초 뒤 목표를 다시 보낸다 → 먼저 그 스크립트부터 끈다.
    - E-stop 을 눌렀다 풀어도 목표는 남는다. Nav2 가 명령을 계속 보내는 동안은 다시 무장이 안 된다.
"""
import subprocess
import sys
import time

import rclpy
from action_msgs.srv import CancelGoal
from std_srvs.srv import SetBool

for pat in ("demo/trip[.]sh", "demo/goal_to[.]sh", "demo/goal[.]sh"):
    subprocess.run(["pkill", "-f", pat], check=False)
for pat in ("goal_to[.]py", "goal_ahead[.]py"):
    subprocess.run(["pkill", "-INT", "-f", pat], check=False)

rclpy.init()
node = rclpy.create_node("demo_stop")
jobs = {
    "무장 해제": (node.create_client(SetBool, "/drive/enable"), SetBool.Request(data=False)),
    "Nav2 목표 취소": (node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal"),
                   CancelGoal.Request()),          # 빈 요청 = 모든 목표 취소
}
sent, done = {}, {}
end = time.monotonic() + 6.0
while time.monotonic() < end and len(done) < len(jobs):
    for name, (cli, req) in jobs.items():
        if name not in sent and cli.service_is_ready():
            sent[name] = cli.call_async(req)
        if name in sent and name not in done and sent[name].done():
            done[name] = sent[name].result()
    rclpy.spin_once(node, timeout_sec=0.05)

ok = True
for name in jobs:
    if name not in done:
        ok = False
        print("🔴 %s: 응답 없음 → E-stop 을 누른다" % name)
    elif name == "무장 해제" and not done[name].success:
        ok = False
        print("🔴 무장 해제 거절됨 → E-stop 을 누른다")
    else:
        extra = " (%d개)" % len(done[name].goals_canceling) if name != "무장 해제" else ""
        print("✅ %s%s" % (name, extra))
print("다시 움직이려면: python3 ~/demo/demo_arm.py  →  bash ~/demo/trip.sh (이어서) 또는 trip.sh new (처음부터)")
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if ok else 1)
