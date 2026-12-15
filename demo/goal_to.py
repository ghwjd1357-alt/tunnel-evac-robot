#!/usr/bin/env python3
"""지도 위 **고정 지점**으로 Nav2 goal 을 보낸다 (시연 12-17 — 복도 왕복).

사용 (젯슨, nav_start.sh 가 떠 있고 무장된 상태):
    python3 goal_to.py 2         ② 옆 복도 중앙까지 가서 반 바퀴 돌아 원점 쪽을 본다
    python3 goal_to.py home      출발점으로 돌아와 처음 방향으로 선다
    python3 goal_to.py 5.0 0.1 90   임의 지점 (x y 방향도)
    python3 goal_to.py 2 --dry   좌표만 보여 준다
보통은 goal_to.sh 로 부른다 (주행 자동 녹화).
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.duration import Duration

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener

MAP_FRAME = "map"
BASE_FRAME = "base_footprint"
TF_WAIT_SEC = 10.0


def yaw_from_quat(q):
    """쿼터니언 → yaw(rad). 평면 주행이라 yaw 만 쓴다."""
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def quat_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class GoalAhead(Node):
    def __init__(self):
        super().__init__("goal_ahead")
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")

    def current_pose(self):
        """map → base_footprint 를 읽어 (x, y, yaw). 못 읽으면 None."""
        deadline = self.get_clock().now() + Duration(seconds=TF_WAIT_SEC)
        while rclpy.ok() and self.get_clock().now() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                tf = self.buf.lookup_transform(
                    MAP_FRAME, BASE_FRAME, rclpy.time.Time())
            except Exception:
                continue
            t = tf.transform.translation
            return t.x, t.y, yaw_from_quat(tf.transform.rotation)
        return None



# ── 지도 위 고정 지점 (12-15 복도 지도 maps_demo/room, 원점 = 출발 테이프) ──────────
#   복도 중앙 y 는 움푹 들어간 곳 바깥 양옆 벽으로 쟀다 (폭 1.68 m).
#   1·2 는 도착 방향 180° — 그 자리에서 제자리로 반 바퀴 돌아 원점 쪽을 본다.
POINTS = {
    "1":    (10.7, 0.09, 180.0),   # ① 옆 복도 중앙 (출발점에서 10.7 m)
    "2":    (14.7, 0.14, 180.0),   # ② 옆 복도 중앙 (14.7 m)
    "home": (0.0, 0.0, 0.0),       # 출발점 · 처음 방향
}


def main(argv=None):
    ap = argparse.ArgumentParser(description="지도 위 고정 지점으로 Nav2 goal 을 보낸다")
    ap.add_argument("target", help="지점 이름 (%s) 또는 x" % " / ".join(POINTS))
    ap.add_argument("y", nargs="?", type=float, help="x 를 줬을 때 y [m]")
    ap.add_argument("yaw", nargs="?", type=float, default=0.0, help="도착 방향 [도]")
    ap.add_argument("--dry", action="store_true", help="계산만 하고 보내지 않는다")
    a = ap.parse_args(argv)
    if a.target in POINTS:
        gx, gy, gyaw_deg = POINTS[a.target]
    else:
        try:
            gx, gy, gyaw_deg = float(a.target), float(a.y), a.yaw
        except (TypeError, ValueError):
            print("🔴 지점 이름(%s) 또는 'x y [방향도]' 를 준다" % " / ".join(POINTS))
            return 2
    print("=" * 62)
    print("  목표  %s  x=%+.2f  y=%+.2f  방향=%+.0f°" % (a.target, gx, gy, gyaw_deg))
    print("=" * 62)
    if a.dry:
        print("  --dry 라 보내지 않는다.")
        return 0

    rclpy.init()
    node = GoalAhead()
    try:
        if not node.client.wait_for_server(timeout_sec=10.0):
            print("🔴 navigate_to_pose 액션 서버가 없다 — nav_start.sh 가 다 떴는지 본다.")
            return 2
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = MAP_FRAME
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        qx, qy, qz, qw = quat_from_yaw(math.radians(gyaw_deg))
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        handle = None
        for attempt in (1, 2, 3):
            send = node.client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, send, timeout_sec=5.0)
            if send.done() and send.result() is not None:
                handle = send.result()
                break
            # 12-15 복도: bt_navigator 가 "Failed to send goal response (timeout)" 을 남기고
            # 응답도 주행도 없이 멈췄다 (한이음 예약 76 '첫 goal 유실'과 같은 모양) → 다시 보낸다.
            # 앞의 것이 사실은 접수됐더라도 새 goal 이 같은 목표로 덮어쓰므로 해가 없다.
            print("  ⚠ %d번째 전송: Nav2 응답 없음(5초) — 다시 보낸다" % attempt)
            goal.pose.header.stamp = node.get_clock().now().to_msg()
        if handle is None or not handle.accepted:
            print("🔴 goal 이 거부됐다.")
            return 1
        t0 = time.monotonic()
        print("  goal 수납됨 — 도착을 기다린다 (Ctrl+C 로 빠져도 로봇은 계속 간다)")
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result)
        res = result.result()
        print("  결과 status = %s%s · %.0f초" % (
            res.status, "  ✅ SUCCEEDED" if res.status == 4 else "", time.monotonic() - t0))
        return 0 if res.status == 4 else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
