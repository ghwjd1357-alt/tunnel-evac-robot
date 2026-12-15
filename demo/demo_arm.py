#!/usr/bin/env python3
"""시연용 한 줄 무장 — 무장 4단계를 스크립트가 대신 밟는다 (텀프로젝트 시연 12-17).

사용 (젯슨에서, agent 가 떠 있고 E-stop 이 풀린 상태):
    python3 demo_arm.py            # 무장만 한다
    python3 demo_arm.py go         # 무장 → 0.20 m/s 로 출발(스텝 응답). Ctrl+C = 명령 끊기(워치독 시연)
    python3 demo_arm.py go 0.15    # 속도 지정 (상한 0.20)
    python3 demo_arm.py go 0.20 5  # 5초 달리고 스스로 명령을 끊는다 (Ctrl+C 와 같다 — 워치독이 세운다)
    → go 를 할 때마다 ~/demo_runs/step_<시각>.csv 로 저장 (t, 명령, 실측)
    python3 demo_arm.py off        # 무장 해제

무장 4단계 (정본 = docs/REAL_ROBOT_VALUES.md §1-f · 펌웨어 rearm_gate.h)
    ① 0 명령을 0.5초 넘게 끊김 없이 보낸다     → z=1 READY
    ② /drive/enable true 서비스를 부른다       → z=3 PENDING (아직 무장 아님)
    ③ 0.5초 동안 비영 명령을 보내지 않는다      → z=2 ARMED, /drive/enabled = true
    ④ 그 뒤에 주행 명령

/drive/diag (geometry_msgs/Vector3, 1초에 1번)
    x = 서비스 호출 수 · y = 최근 사건 번호 · z = 상태
    z: 0 DISARMED / 1 READY / 2 ARMED / 3 PENDING / 4 ARMING

🔴 Ctrl+C 를 누르면 이 스크립트는 **0 명령도 보내지 않고 그냥 멈춘다.**
   그래야 펌웨어 워치독(명령이 0.5초 끊기면 정지)이 바퀴를 세우는 장면이 된다.
   그 대신 E-stop 담당자가 버튼을 잡고 있어야 한다.

저장소의 다른 파일을 부르지 않는다 — ~/demo 폴더째 젯슨에 복사해서 쓴다.
"""

import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

SPEED_DEFAULT = 0.20   # [m/s] 시연 기본 속도 (사용자 12-16 — Nav2 주행 최고 속도와 같다)
SPEED_MAX = 0.20       # [m/s] Nav2 nav2_params_real_db.yaml max_velocity 와 같은 상한 — 이보다 빠르게는 안 보낸다
RUNS_DIR = os.path.expanduser("~/demo_runs")
ODOM_WHEEL_BASE = 0.859  # [m] 펌웨어 ODOM_WHEEL_BASE 와 같은 값 (왼쪽/오른쪽 거리 풀기용)

STATE_NAME = {0: "DISARMED(꺼짐)", 1: "READY(준비)", 2: "ARMED(무장)",
              3: "PENDING(대기)", 4: "ARMING(처리 중)"}
EVENT_NAME = {0: "정상", 1: "E-stop 이 눌려 있음", 2: "0 명령 유지가 부족함",
              3: "이미 무장(또는 진행 중)", 4: "E-stop 으로 풀림",
              5: "이상한 명령값(NaN)", 6: "무장 전에 주행 명령이 들어옴",
              7: "펌웨어 시간 초과", 8: "응답 전송 실패"}


class DemoArm(Node):
    def __init__(self):
        super().__init__("demo_arm")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.cli = self.create_client(SetBool, "/drive/enable")
        self.diag = None       # 마지막 (x, y, z)
        self.enabled = None    # 마지막 /drive/enabled
        self.estop = None      # 마지막 /estop/state (true = 눌림)
        self.odom = []         # (시각, 실제 속도) — 화면 표시·CSV 용 (펌웨어 필터를 거쳐 조금 늦다)
        self.pose = []         # (시각, x, y, yaw) — 정지 시간·왼쪽/오른쪽 비교용 (필터 없음)
        self.create_subscription(Vector3, "/drive/diag", self._diag, qos_profile_sensor_data)
        self.create_subscription(Bool, "/drive/enabled", self._en, qos_profile_sensor_data)
        self.create_subscription(Bool, "/estop/state", self._estop, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._odom, qos_profile_sensor_data)

    # ── 받은 값 저장 ──
    def _diag(self, m):
        self.diag = (int(m.x), int(m.y), int(m.z))

    def _en(self, m):
        self.enabled = bool(m.data)

    def _estop(self, m):
        self.estop = bool(m.data)

    def _odom(self, m):
        now = time.monotonic()
        self.odom.append((now, m.twist.twist.linear.x))
        p = m.pose.pose
        self.pose.append((now, p.position.x, p.position.y,
                          2.0 * math.atan2(p.orientation.z, p.orientation.w)))

    # ── 도우미 ──
    def state(self):
        return self.diag[2] if self.diag else -1

    def pump(self, sec):
        """sec 초 동안 메시지만 받는다 (명령은 안 보낸다)."""
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, vx, sec, hz=20.0):
        """sec 초 동안 vx 명령을 hz 번/초로 보낸다."""
        msg = Twist()
        msg.linear.x = float(vx)
        end = time.monotonic() + sec
        while time.monotonic() < end:
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=1.0 / hz)

    def call(self, value):
        """/drive/enable 서비스를 부르고 응답을 돌려준다 (실패하면 None)."""
        if not self.cli.wait_for_service(timeout_sec=5.0):
            return None
        req = SetBool.Request()
        req.data = bool(value)
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result()

    def wait_for(self, check, sec):
        """check() 가 참이 될 때까지 최대 sec 초 기다린다."""
        end = time.monotonic() + sec
        while time.monotonic() < end:
            if check():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return check()

    def show(self):
        if not self.diag:
            return "진단값 없음"
        x, y, z = self.diag
        return "z=%d %s · y=%d %s · 서비스 호출 %d회 · enabled=%s" % (
            z, STATE_NAME.get(z, "?"), y, EVENT_NAME.get(y, "?"), x, self.enabled)


def arm(node):
    """무장 4단계. 성공하면 True."""
    # 0) 펌웨어가 보이는가 — /drive/diag 는 1초에 1번이라 넉넉히 기다린다
    if not node.wait_for(lambda: node.diag is not None and node.estop is not None, 4.0):
        print("❌ /drive/diag 가 안 온다 → agent 가 떠 있는지, Teensy USB 가 꽂혔는지 본다")
        return False
    if node.estop:
        print("❌ E-stop 이 눌려 있다 → 해제하고 다시 실행")
        return False
    if node.state() == 2:
        print("✅ 이미 무장돼 있다 · " + node.show())
        return True

    for attempt in (1, 2):
        # ① 0 명령 1.5초 (펌웨어는 0.5초 필요 — 여유를 둔다) → READY
        print("① 0 명령 보내는 중 (1.5초)...")
        node.send(0.0, 1.5)
        # ② 서비스 호출
        print("② /drive/enable true 호출")
        res = node.call(True)
        if res is None:
            print("❌ /drive/enable 서비스가 응답하지 않는다 → 🔴 E-stop 을 누르고 agent 를 확인한다")
            return False
        if not res.success:
            node.pump(1.2)   # 거절 이유(y)가 진단값에 실릴 때까지 1초 기다린다
            print("   거절됨: %s · %s" % (res.message, node.show()))
            if attempt == 1:
                print("   한 번 더 시도한다")
                continue
            return False
        # ③ 0.5초 장벽 — 비영 명령을 보내면 안 된다. 1.5초 기다린다
        print("③ 장벽 대기 (1.5초)...")
        node.pump(1.5)
        if node.wait_for(lambda: node.state() == 2 and node.enabled, 2.5):
            print("✅ 무장 완료 · " + node.show())
            return True
        print("❌ 서비스는 성공했는데 무장 상태가 안 보인다 · " + node.show())
        return False
    return False


def side_distance(pose, t0, t1):
    """t0~t1 동안 왼쪽·오른쪽 바퀴가 간 거리 [m]. /odom 위치를 거꾸로 풀어 구한다."""
    left = right = 0.0
    for a, b in zip(pose, pose[1:]):
        if a[0] < t0 or b[0] > t1:
            continue
        dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
        head = a[3] + dyaw / 2.0
        ds = (b[1] - a[1]) * math.cos(head) + (b[2] - a[2]) * math.sin(head)
        left += ds - dyaw * ODOM_WHEEL_BASE / 2.0
        right += ds + dyaw * ODOM_WHEEL_BASE / 2.0
    return left, right


def stop_time(pose, t_cut):
    """명령을 끊은 뒤 멈추기까지 [s]. 못 멈췄거나 원래 안 움직였으면 None.

    /odom 의 속도 값은 펌웨어 필터 때문에 약 0.5초 늦게 0 이 된다 → 움직인 거리로 다시 계산한다.
    멈춤 = 끊기 직전 속도의 5 % 미만 (보고서 6장 워치독 표와 같은 기준).
    """
    def speed(a, b):
        return math.hypot(b[1] - a[1], b[2] - a[2]) / max(b[0] - a[0], 1e-6)
    before = [p for p in pose if t_cut - 0.5 <= p[0] <= t_cut]
    if len(before) < 5:
        return None
    cruise = speed(before[0], before[-1])
    if cruise < 0.02:
        return None
    k = 2                                     # 표본 2칸(약 0.04초) 동안 간 거리로 속도를 낸다
    after = [p for p in pose if p[0] >= t_cut]
    v = [((a[0] + b[0]) / 2.0 - t_cut, speed(a, b)) for a, b in zip(after, after[k:])]
    moving = [i for i, (_, s) in enumerate(v) if s >= 0.05 * cruise]
    if not v or (moving and moving[-1] == len(v) - 1):
        return None
    return v[moving[-1] + 1][0] if moving else 0.0


def save_run(node, speed, t_start, t_cut):
    """이번 회차를 CSV 로 남긴다 — 노트북에서 다시 보여 줄 때 쓴다."""
    os.makedirs(RUNS_DIR, exist_ok=True)
    path = os.path.join(RUNS_DIR, "step_%s.csv" % time.strftime("%H%M%S"))
    with open(path, "w") as f:
        f.write("t,cmd,measured\n")   # t = 출발 명령 순간을 0 으로 한 초
        for t, v in node.odom:
            if t < t_start - 1.0:
                continue
            cmd = speed if t_start <= t < t_cut else 0.0
            f.write("%.3f,%.3f,%.4f\n" % (t - t_start, cmd, v))
    print("💾 저장: %s" % path)


def go(node, speed, seconds=None):
    """speed 로 바퀴를 돌린다. Ctrl+C(또는 seconds 초 경과) = 명령 끊기 → 워치독 정지 시간을 잰다."""
    if seconds:
        print("▶ %.2f m/s 로 %.1f초 달린 뒤 스스로 명령을 끊는다 (Ctrl+C 로 더 일찍 끊어도 된다)"
              % (speed, seconds))
    else:
        print("▶ %.2f m/s 주행 명령 중 — Ctrl+C 를 누르면 명령을 끊는다 (0 명령도 안 보낸다)" % speed)
    msg = Twist()
    msg.linear.x = float(speed)
    last_print = 0.0
    t_start = time.monotonic()
    try:
        while True:
            node.pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if seconds and now - t_start >= seconds:
                break                      # 정해진 시간 — Ctrl+C 와 똑같이 그냥 끊는다
            if node.state() != 2:
                # E-stop 등으로 무장이 풀렸다 — 더 보내도 펌웨어가 무시하지만 깔끔하게 끝낸다
                print("\n⏹ 무장이 풀렸다 · " + node.show())
                print("   다시 돌리려면 E-stop 해제 후 이 명령을 다시 실행")
                node.pump(1.0)
                save_run(node, speed, t_start, now)
                return
            if now - last_print >= 0.5 and node.odom:
                print("\r   명령 %.3f · 실제 %.3f m/s   " % (speed, node.odom[-1][1]),
                      end="", flush=True)
                last_print = now
    except KeyboardInterrupt:
        pass
    t_cut = time.monotonic()
    print("\n✂ 명령 끊음 — 펌웨어 워치독이 세우는지 본다...")
    node.pump(2.0)
    stopped = stop_time(node.pose, t_cut)
    if stopped is None:
        print("🔴 2초가 지나도 멈췄다고 볼 수 없다 → E-stop!")
    else:
        print("✅ 끊은 뒤 %.2f 초에 정지 (워치독 0.5초 + 바퀴가 서는 시간)" % stopped)
    left, right = side_distance(node.pose, t_start, t_cut)
    print("   간 거리: 왼쪽 %.2f m · 오른쪽 %.2f m" % (left, right))
    if max(left, right) > 0.2 and min(left, right) < 0.8 * max(left, right):
        print("🔴 한쪽이 덜 세어졌다 → 엔코더 선(FL 10·11 / RL 12·20 / FR 14·15 / RR 16·17) 확인, 주행 금지")
    print("   " + node.show())
    save_run(node, speed, t_start, t_cut)


def main():
    args = sys.argv[1:]
    mode = args[0] if args else "arm"
    if mode not in ("arm", "go", "off"):
        print(__doc__)
        return 2
    speed = SPEED_DEFAULT
    seconds = None
    if mode == "go" and len(args) > 1:
        speed = float(args[1])
        if not 0.0 < speed <= SPEED_MAX:
            print("❌ 속도는 0 초과 %.2f 이하만 받는다 (Nav2 상한과 같다)" % SPEED_MAX)
            return 2
    if mode == "go" and len(args) > 2:
        seconds = float(args[2])
        if not 0.5 <= seconds <= 20.0:
            print("❌ 시간은 0.5~20 초만 받는다")
            return 2

    # Ctrl+C 를 rclpy 가 아니라 이 스크립트가 받게 한다 (끊은 뒤에도 /odom 을 계속 읽기 위해)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DemoArm()
    try:
        if mode == "off":
            node.pump(1.5)
            res = node.call(False)
            if res is None:
                print("❌ 서비스 응답 없음 → E-stop 으로 세운다")
                return 1
            node.pump(1.2)
            print("⏹ 해제 %s · %s" % ("성공" if res.success else "실패", node.show()))
            return 0 if res.success else 1
        if not arm(node):
            return 1
        if mode == "go":
            go(node, speed, seconds)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
