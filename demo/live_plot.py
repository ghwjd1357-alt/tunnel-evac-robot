#!/usr/bin/env python3
"""시연용 실시간 그래프 — 명령 속도 vs 실제 바퀴 속도 (노트북에서 띄운다).

사용 (보통은 demo_view.sh / replay.sh 가 부른다):
    python3 live_plot.py                    실시간 (/cmd_vel 과 /odom 을 받아 최근 10초를 그린다)
    python3 live_plot.py --no-save          실시간이지만 회차 저장 안 함 (bag 재생 때)
    python3 live_plot.py --replay a.csv     저장된 회차를 실제 속도(1배속)로 다시 그린다

그리는 것
    명령 (주황 계단)   /cmd_vel linear.x — demo_arm.py 또는 Nav2 가 Teensy 에 보낸 속도
    실측 (파란 선)     /odom twist linear.x — Teensy 가 엔코더로 잰 속도 (초당 50번)
    명령이 0.3초 넘게 안 오면 명령선을 0 으로 내린다 → 워치독 장면에서 '명령이 끊긴 순간'이 보인다.

회차 자동 저장 (실시간일 때)
    명령이 0 이 아닌 값으로 바뀌면 회차 시작, 3초 동안 비영 명령이 없으면 끝.
    → ~/demo_runs/live_<시각>_<step|nav>.csv 와 .png
    step = 한 가지 속도만 보낸 회차(demo_arm.py go), nav = 그 밖(Nav2 주행)

시간은 '노트북이 받은 시각'으로 잰다 — 젯슨과 노트북 시계가 달라도 어긋나지 않는다.
"""

import argparse
import bisect
import csv
import os
import signal
import sys
import threading
import time

import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt                       # noqa: E402
from matplotlib import font_manager                   # noqa: E402
from matplotlib.animation import FuncAnimation        # noqa: E402

WINDOW = 10.0        # [s] 화면에 보이는 시간 폭
Y_MIN, Y_MAX = -0.05, 0.25
CMD_HOLD = 0.3       # [s] 명령이 이만큼 안 오면 0 으로 본다
RUN_END = 3.0        # [s] 비영 명령이 이만큼 없으면 회차 끝
RUNS_DIR = os.path.expanduser("~/demo_runs")
C_CMD, C_MEAS = "#E69F00", "#0072B2"   # 주황 · 파랑 (색약도 구분되는 Okabe-Ito)


FONT_FILES = (  # 한글 글꼴 — 파일로 직접 등록한다 (matplotlib 글꼴 목록이 오래돼도 되게)
    os.path.expanduser("~/.local/share/fonts/NanumGothic-Regular.ttf"),
    "/usr/share/fonts/truetype/nanum/NanumGothic.ttf",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
)


def korean_font():
    for path in FONT_FILES:
        if os.path.exists(path):
            try:
                font_manager.fontManager.addfont(path)
                plt.rcParams["font.family"] = font_manager.FontProperties(fname=path).get_name()
                break
            except Exception:  # noqa: BLE001 — 다음 후보로
                continue
    plt.rcParams["axes.unicode_minus"] = False


def place_right_half(fig):
    """창을 화면 오른쪽 절반에 놓는다 (왼쪽은 RViz)."""
    try:
        win = fig.canvas.manager.window
        sw, sh = win.winfo_screenwidth(), win.winfo_screenheight()
        win.wm_geometry("%dx%d+%d+%d" % (sw // 2, sh - 80, sw // 2, 0))
    except Exception:  # noqa: BLE001 — 창 배치는 실패해도 그래프는 뜬다
        pass


def arm_snapshot(fig, snap):
    """시험용: snap = (경로, 초) 이면 그 초 뒤 그림을 저장하고 창을 닫는다."""
    if not snap:
        return
    path, sec = snap
    timer = fig.canvas.new_timer(interval=int(sec * 1000))
    timer.single_shot = True

    def shot():
        fig.savefig(path, dpi=80)
        plt.close(fig)
    timer.add_callback(shot)
    timer.start()


def make_axes(title):
    korean_font()
    fig, ax = plt.subplots(figsize=(9, 6))
    fig.canvas.manager.set_window_title(title)
    ax.set_ylim(Y_MIN, Y_MAX)
    ax.set_xlabel("시간 [s]", fontsize=13)
    ax.set_ylabel("속도 [m/s]", fontsize=13)
    ax.grid(True, alpha=0.3)
    (l_cmd,) = ax.plot([], [], color=C_CMD, lw=3, drawstyle="steps-post", label="명령 (/cmd_vel)")
    (l_meas,) = ax.plot([], [], color=C_MEAS, lw=2.5, label="실측 (/odom, 엔코더)")
    ax.legend(loc="upper left", fontsize=12)
    note = ax.text(0.99, 0.97, "", transform=ax.transAxes, ha="right", va="top",
                   fontsize=13, color="#C00000")
    place_right_half(fig)
    return fig, ax, l_cmd, l_meas, note


def save_run(rows, kind, title_time):
    """rows = [(t, cmd, meas)] → CSV + PNG."""
    os.makedirs(RUNS_DIR, exist_ok=True)
    base = os.path.join(RUNS_DIR, "live_%s_%s" % (title_time, kind))
    with open(base + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "cmd", "measured"])
        for t, c, m in rows:
            w.writerow(["%.3f" % t, "%.3f" % c, "%.4f" % m])
    fig, ax = plt.subplots(figsize=(9, 5))
    ax.plot([r[0] for r in rows], [r[1] for r in rows], color=C_CMD, lw=3,
            drawstyle="steps-post", label="명령")
    ax.plot([r[0] for r in rows], [r[2] for r in rows], color=C_MEAS, lw=2.5, label="실측")
    ax.set_ylim(Y_MIN, Y_MAX)
    ax.set_xlabel("시간 [s]")
    ax.set_ylabel("속도 [m/s]")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left")
    fig.savefig(base + ".png", dpi=120, bbox_inches="tight")
    plt.close(fig)
    print("💾 회차 저장: %s.csv / .png" % base, flush=True)


# ─────────────────────────── 실시간 ───────────────────────────
class Live:
    def __init__(self, save):
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        self.rclpy = rclpy
        # Ctrl+C·종료 신호는 rclpy 가 아니라 이 프로그램이 받아 창부터 닫는다 (멈춘 창이 남지 않게)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("demo_live_plot")
        self.lock = threading.Lock()
        self.cmd = []     # (t, linear, angular)
        self.meas = []    # (t, v)
        self.save = save
        self.run_start = None
        self.last_nonzero = None
        self.t0 = time.monotonic()
        sd = qos_profile_sensor_data   # best effort = 핫스팟에서 재전송으로 밀리지 않는다
        self.node.create_subscription(Twist, "/cmd_vel", self._cmd, sd)
        self.node.create_subscription(Odometry, "/odom", self._odom, sd)
        self.running = True
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def _spin(self):
        # 창을 닫으면 running=False → 이 반복이 끝난 뒤에 ROS 를 내린다 (그냥 내리면 코어 덤프 메시지가 뜬다)
        while self.running and self.rclpy.ok():
            try:
                self.rclpy.spin_once(self.node, timeout_sec=0.1)
            except Exception:  # noqa: BLE001 — 끄는 중에 나는 예외는 무시하고 끝낸다
                break

    def _cmd(self, m):
        t = time.monotonic()
        with self.lock:
            self.cmd.append((t, m.linear.x, m.angular.z))
            if m.linear.x != 0.0 or m.angular.z != 0.0:
                if self.run_start is None and (self.last_nonzero is None
                                               or t - self.last_nonzero > 1.5):
                    self.run_start = t
                self.last_nonzero = t

    def _odom(self, m):
        with self.lock:
            self.meas.append((time.monotonic(), m.twist.twist.linear.x))

    def cmd_at(self, t, times=None):
        """시각 t 의 명령 (CMD_HOLD 넘게 안 왔으면 0). times = self.cmd 의 시각 목록(속도용)."""
        if times is None:
            times = [c[0] for c in self.cmd]
        i = bisect.bisect_right(times, t) - 1
        if i < 0 or t - times[i] > CMD_HOLD:
            return 0.0
        return self.cmd[i][1]

    def maybe_finish_run(self):
        now = time.monotonic()
        with self.lock:
            if self.run_start is None or now - self.last_nonzero < RUN_END:
                return
            t_s, t_e = self.run_start - 1.0, now
            self.run_start = None
            meas = [(t, v) for t, v in self.meas if t_s <= t <= t_e]
            cmds = [c for c in self.cmd if t_s <= c[0] <= t_e]
            times = [c[0] for c in self.cmd]
            rows = [(t - (t_s + 1.0), self.cmd_at(t, times), v) for t, v in meas]
        nz = {round(c[1], 3) for c in cmds if c[1] != 0.0 or c[2] != 0.0}
        turn = any(c[2] != 0.0 for c in cmds)
        kind = "step" if len(nz) == 1 and not turn else "nav"
        if self.save and rows:
            save_run(rows, kind, time.strftime("%H%M%S"))

    def run(self, snap=None):
        fig, ax, l_cmd, l_meas, note = make_axes("명령 vs 실측 속도 (실시간)")
        arm_snapshot(fig, snap)

        def update(_):
            now = time.monotonic()
            with self.lock:
                cut = now - 120.0                     # 메모리는 2분치만 둔다
                self.meas = [m for m in self.meas if m[0] > cut or (
                    self.run_start and m[0] > self.run_start - 2)]
                self.cmd = [c for c in self.cmd if c[0] > cut or (
                    self.run_start and c[0] > self.run_start - 2)]
                meas = [(t - now, v) for t, v in self.meas if now - t <= WINDOW]
                ts = [-WINDOW + i * 0.02 for i in range(int(WINDOW / 0.02) + 1)]
                times = [c[0] for c in self.cmd]
                cmdline = [(dt, self.cmd_at(now + dt, times)) for dt in ts]
                last_meas = self.meas[-1][0] if self.meas else None
            l_meas.set_data([m[0] for m in meas], [m[1] for m in meas])
            l_cmd.set_data([c[0] for c in cmdline], [c[1] for c in cmdline])
            ax.set_xlim(-WINDOW, 0)
            if last_meas is None or now - last_meas > 2.0:
                note.set_text("데이터 없음 — 젯슨 연결 확인 (핫스팟 · peers.sh)")
            else:
                note.set_text("")
            self.maybe_finish_run()
            return l_cmd, l_meas, note

        anim = FuncAnimation(fig, update, interval=50, blit=False)  # noqa: F841
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: plt.close("all"))
        try:
            plt.show()
        except KeyboardInterrupt:
            pass
        self.running = False
        self.thread.join(timeout=2.0)
        self.node.destroy_node()
        self.rclpy.shutdown()


# ─────────────────────────── 다시 보기 ───────────────────────────
def replay(path, snap=None):
    with open(path) as f:
        rows = [(float(r["t"]), float(r["cmd"]), float(r["measured"])) for r in csv.DictReader(f)]
    if not rows:
        print("빈 파일: %s" % path)
        return 1
    name = os.path.basename(path)
    fig, ax, l_cmd, l_meas, note = make_axes("다시 보기 — %s" % name)
    t_first, t_last = rows[0][0], rows[-1][0]
    ax.set_xlim(t_first, max(t_last, t_first + WINDOW))
    note.set_text("다시 보기: %s" % name)
    arm_snapshot(fig, snap)
    note.set_color("#555555")
    start = time.monotonic()

    def update(_):
        t_now = t_first + (time.monotonic() - start)       # 1배속
        shown = [r for r in rows if r[0] <= t_now]
        l_cmd.set_data([r[0] for r in shown], [r[1] for r in shown])
        l_meas.set_data([r[0] for r in shown], [r[2] for r in shown])
        return l_cmd, l_meas

    anim = FuncAnimation(fig, update, interval=50, blit=False)  # noqa: F841
    plt.show()
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--replay", help="저장된 회차 CSV 를 다시 그린다")
    ap.add_argument("--no-save", action="store_true", help="실시간이지만 회차 저장 안 함")
    ap.add_argument("--snapshot", nargs=2, metavar=("PNG", "SEC"),
                    help="시험용: SEC 초 뒤 화면을 PNG 로 저장하고 끝낸다")
    a = ap.parse_args()
    snap = (a.snapshot[0], float(a.snapshot[1])) if a.snapshot else None
    if a.replay:
        return replay(a.replay, snap)
    Live(save=not a.no_save).run(snap)
    return 0


if __name__ == "__main__":
    sys.exit(main())
