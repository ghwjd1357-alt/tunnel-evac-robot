#!/usr/bin/env python3
"""상태 점검 — 시연 전에 '지금 로봇이 시연할 수 있는 상태인가'를 한 번에 본다.

사용 (젯슨에서 — 보통은 check.sh 로 부른다):
    python3 check.py          # 한 번 점검: 6초 모아서 항목별 🟢/🔴
    python3 check.py watch    # 감시: 5초마다 한 줄. 문제가 생기면 그 줄에 🔴 (Ctrl+C 로 끝)
                              #       기록 = ~/demo_runs/watch_<날짜시각>.log

보는 것
    scan      라이다가 초당 몇 번 오나             (정상 ≈ 10, 3 미만이면 🔴)
    odom      바퀴 속도가 초당 몇 번 오나           (정상 ≈ 50, 20 미만이면 🔴)
    diag      무장 상태 z · 최근 사건 y · 서비스 호출 수 x  (x 가 줄면 Teensy 가 재부팅된 것)
    estop     E-stop 눌림 여부
    map→odom  지도 위 위치추정이 살아 있나          (마지막 갱신이 2초 넘게 지나면 🔴)
    nav2      목표를 받을 준비가 됐나
    cmd_vel   대기 중에 누가 계속 명령을 보내나      (보내고 있으면 워치독 시연이 안 된다)
"""

import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

STATE = {0: "꺼짐", 1: "준비", 2: "무장", 3: "대기", 4: "처리중"}
EVENT = {0: "정상", 1: "E-stop 눌림", 2: "0명령 부족", 3: "이미 무장", 4: "E-stop 으로 풀림",
         5: "NaN 명령", 6: "무장 전 주행명령", 7: "펌웨어 시간초과", 8: "응답 실패"}
WINDOW = 5.0  # [s] 초당 몇 번인지 셀 때 보는 구간


class Check(Node):
    def __init__(self):
        super().__init__("demo_check")
        self.t = {"scan": [], "odom": [], "cmd": []}   # 받은 시각들
        self.cmd_nonzero = 0.0                         # 마지막 비영 명령 시각
        self.diag = None
        self.diag_t = 0.0
        self.x_max = None                              # 지금까지 본 x 최대 (재부팅 감지)
        self.reboot = False
        self.estop = None
        self.fw = None
        sd = qos_profile_sensor_data
        self.create_subscription(LaserScan, "/scan", lambda m: self._tick("scan"), sd)
        self.create_subscription(Odometry, "/odom", lambda m: self._tick("odom"), sd)
        self.create_subscription(Twist, "/cmd_vel", self._cmd, sd)
        self.create_subscription(Vector3, "/drive/diag", self._diag, sd)
        self.create_subscription(Bool, "/estop/state", self._estop, sd)
        self.create_subscription(String, "/firmware/info", self._fw, 10)
        self.tfbuf = Buffer()
        self.tfl = TransformListener(self.tfbuf, self)

    def _tick(self, key):
        self.t[key].append(time.monotonic())

    def _cmd(self, m):
        self._tick("cmd")
        if m.linear.x != 0.0 or m.angular.z != 0.0:
            self.cmd_nonzero = time.monotonic()

    def _diag(self, m):
        x = int(m.x)
        if self.x_max is not None and x < self.x_max:
            self.reboot = True          # 서비스 호출 수가 줄었다 = 보드가 다시 켜졌다
        self.x_max = x if self.x_max is None else max(self.x_max, x)
        self.diag = (x, int(m.y), int(m.z))
        self.diag_t = time.monotonic()

    def _estop(self, m):
        self.estop = bool(m.data)

    def _fw(self, m):
        self.fw = m.data

    def hz(self, key):
        now = time.monotonic()
        self.t[key] = [s for s in self.t[key] if now - s <= WINDOW]
        return len(self.t[key]) / WINDOW

    def map_age(self):
        """map→odom 이 마지막으로 갱신된 지 몇 초인가 (없으면 None)."""
        try:
            tf = self.tfbuf.lookup_transform("map", "odom", Time())
        except Exception:  # noqa: BLE001 — 아직 없거나 끊긴 것
            return None
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        return time.time() - stamp

    def nav2_ready(self):
        # 이름만 보면 안 된다 — 관제 웹(rosbridge)이 구독만 해도 이름이 생긴다. 보내는 쪽이 있어야 Nav2 다
        return self.count_publishers("/navigate_to_pose/_action/status") > 0

    def cmd_publishers(self):
        return sorted({i.node_name for i in self.get_publishers_info_by_topic("/cmd_vel")})

    def pump(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # ── 한 줄 요약 (watch) ──
    def line(self):
        bad = []
        scan, odom, cmd = self.hz("scan"), self.hz("odom"), self.hz("cmd")
        if scan < 3:
            bad.append("라이다 멈춤 → fix_lidar.sh")
        if odom < 20:
            bad.append("바퀴 신호 없음 → Teensy/agent")
        diag_old = time.monotonic() - self.diag_t > 3.0
        if self.diag is None or diag_old:
            dtxt = "diag 없음"
            bad.append("진단 끊김 → Teensy/agent")
        else:
            x, y, z = self.diag
            dtxt = "z=%d %s (y=%d %s, x=%d)" % (z, STATE.get(z, "?"), y, EVENT.get(y, "?"), x)
            if z != 2:
                bad.append("무장 아님 → demo_arm.py")
        if self.reboot:
            bad.append("Teensy 재부팅 있었음")
        etxt = {None: "estop ?", True: "E-stop 눌림", False: "estop 풀림"}[self.estop]
        if self.estop:
            bad.append("E-stop 눌림")
        age = self.map_age()
        if age is None:
            mtxt = "map→odom 없음"
            bad.append("위치추정 없음 → nav_start.sh")
        else:
            mtxt = "map→odom %.1fs 전" % age
            if age > 2.0:
                bad.append("위치추정 멈춤 → 스택 재기동")
        idle_cmd = cmd > 0 and time.monotonic() - self.cmd_nonzero > 2.0
        ctxt = "cmd_vel %.0fHz%s" % (cmd, " (0명령 흐름)" if idle_cmd else "")
        txt = "%s  scan %4.1fHz  odom %4.1fHz  %s  %s  %s  %s" % (
            time.strftime("%H:%M:%S"), scan, odom, dtxt, etxt, mtxt, ctxt)
        return txt + ("  🔴 " + " · ".join(bad) if bad else "  🟢")


def ips():
    try:
        return subprocess.run(["hostname", "-I"], capture_output=True, text=True,
                              timeout=2).stdout.strip()
    except Exception:  # noqa: BLE001
        return "?"


def temp_c():
    best = None
    base = "/sys/class/thermal"
    if os.path.isdir(base):
        for z in os.listdir(base):
            try:
                with open(os.path.join(base, z, "temp")) as f:
                    v = int(f.read().strip()) / 1000.0
                best = v if best is None else max(best, v)
            except Exception:  # noqa: BLE001
                pass
    return best


def once(node):
    print("6초 동안 모으는 중...")
    node.pump(6.0)
    ok = True

    def row(good, name, text):
        nonlocal ok
        ok = ok and good is not False
        mark = {True: "🟢", False: "🔴", None: "⚪"}[good]
        print("%s %-10s %s" % (mark, name, text))

    scan, odom = node.hz("scan"), node.hz("odom")
    row(scan >= 3, "scan", "%.1f Hz (정상 ≈ 10)" % scan)
    row(odom >= 20, "odom", "%.1f Hz (정상 ≈ 50)" % odom)
    if node.diag is None:
        row(False, "diag", "안 온다 → agent 가 떠 있나, Teensy USB")
    else:
        x, y, z = node.diag
        row(True if z == 2 else None, "diag",
            "z=%d %s · y=%d %s · x=%d%s" % (z, STATE.get(z, "?"), y, EVENT.get(y, "?"), x,
                                           "" if z == 2 else "  (무장은 demo_arm.py)"))
    row(None if node.estop is None else not node.estop, "estop",
        {None: "안 온다", True: "눌림 → 해제", False: "풀림"}[node.estop])
    age = node.map_age()
    row(None if age is None else age <= 2.0, "map→odom",
        "없음 (지도 스택 전이면 정상)" if age is None else "%.1f s 전 갱신" % age)
    row(True if node.nav2_ready() else None, "nav2",
        "목표 받을 준비 됨" if node.nav2_ready() else "안 떠 있음 (nav_start.sh 전이면 정상)")
    cmd = node.hz("cmd")
    pubs = node.cmd_publishers()
    flowing = cmd > 0 and time.monotonic() - node.cmd_nonzero > 2.0
    row(False if flowing else True, "cmd_vel",
        ("대기 중에 %.0f Hz 로 흐른다 → 워치독 시연이 안 된다. 보내는 노드: %s" % (cmd, pubs))
        if flowing else "대기 중 조용함 (발행자 %s)" % (pubs or "없음"))
    if node.fw:
        f = {k.strip(): v.strip() for k, _, v in
             (p.partition("=") for p in node.fw.split(";")) if k.strip() in ("version", "build")}
        print("ℹ 펌웨어   %s · build %s" % (f.get("version", "?"), f.get("build", "?")))
    else:
        print("ℹ 펌웨어   /firmware/info 아직 안 옴 (5초마다 나온다)")
    t = temp_c()
    print("ℹ 젯슨     IP %s · 최고 온도 %s · ROS_DOMAIN_ID=%s · peers=%s" % (
        ips(), "%.0f°C" % t if t else "?", os.environ.get("ROS_DOMAIN_ID", "0(기본)"),
        "켜짐" if os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE") else "없음"))
    print("결과: " + ("🟢 시연 가능" if ok else "🔴 위 빨간 줄부터 해결"))
    return 0 if ok else 1


def watch(node):
    runs = os.path.expanduser("~/demo_runs")
    os.makedirs(runs, exist_ok=True)
    path = os.path.join(runs, "watch_%s.log" % time.strftime("%m%d_%H%M"))
    print("감시 시작 — 5초마다 한 줄 · Ctrl+C 로 끝 · 기록 %s" % path)
    node.pump(5.0)
    with open(path, "a") as log:
        try:
            while True:
                line = node.line()
                print(line, flush=True)
                log.write(line + "\n")
                log.flush()
                node.pump(5.0)
        except KeyboardInterrupt:
            print("\n감시 끝 · 기록 %s" % path)
    return 0


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "once"
    if mode not in ("once", "watch"):
        print(__doc__)
        return 2
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Check()
    try:
        return watch(node) if mode == "watch" else once(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
