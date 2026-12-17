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

화면 전환 (그래프 창을 클릭한 뒤 키를 누른다)
    1   그래프만 화면 가득   (장면 3 스텝 응답·워치독 — 시작할 때 이 상태)
    2   오른쪽 절반으로     (장면 4 사람 피하기 — 뒤에 있던 RViz 가 왼쪽에 드러난다)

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

WINDOW = 20.0        # [s] 화면에 보이는 시간 폭 (--window 로 바꾼다). 0 = 출발 명령 순간
PRE = 2.0            # [s] 출발 전 이만큼 먼저 보여 준다 (왼쪽 끝 = -2초) — 계단이 화면 안쪽에서 보이게
Y_MIN, Y_MAX = -0.02, 0.25
CMD_HOLD = 0.12      # [s] 명령이 이만큼 안 오면 0 으로 본다 (명령은 초당 20번 · 0.3 이면 끊긴 순간보다 늦게 그려져 워치독 지연이 짧아 보였다)
LATE = 0.45          # [s] 명령 사이가 이보다 짧으면 무선이 늦은 것으로 보고 이어 그린다 (12-17 핫스팟에서 0 으로 톱니처럼 보였다)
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


def place(fig, mode):
    """mode 'full' = 화면 가득(장면 3) · 'half' = 오른쪽 절반(장면 4, 왼쪽은 RViz)."""
    try:
        win = fig.canvas.manager.window
        sw, sh = win.winfo_screenwidth(), win.winfo_screenheight()
        if mode == "full":
            win.wm_geometry("%dx%d+0+0" % (sw, sh - 80))
            win.lift()
        else:
            win.wm_geometry("%dx%d+%d+0" % (sw // 2, sh - 80, sw // 2))
    except Exception:  # noqa: BLE001 — 창 배치는 실패해도 그래프는 뜬다
        pass


def bind_keys(fig):
    def on_key(ev):
        if ev.key == "1":
            place(fig, "full")
        elif ev.key == "2":
            place(fig, "half")
    fig.canvas.mpl_connect("key_press_event", on_key)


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


def style_axes(ax, size=14):
    """깔끔하되 꾸미지 않는다 — 위·오른쪽 테두리 없음, 가로 격자만 옅게, 범례는 위쪽 한 줄."""
    ax.set_ylim(Y_MIN, Y_MAX)
    ax.set_xlabel("시간 [s]", fontsize=size)
    ax.set_ylabel("속도 [m/s]", fontsize=size)
    ax.tick_params(labelsize=size - 2)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.grid(True, axis="y", color="#DDDDDD", lw=0.8)
    ax.set_axisbelow(True)


START_VIEW = "full"   # --view 로 바꾼다


def screen_scale():
    """화면 폭 1920 px 기준 배율 — 고해상도 노트북에서 글자·선을 그만큼 키운다."""
    try:
        import tkinter
        r = tkinter.Tk()
        r.withdraw()
        sw = r.winfo_screenwidth()
        r.destroy()
        return max(1.0, sw / 1920.0)
    except Exception:  # noqa: BLE001
        return 1.0


def make_axes(title):
    korean_font()
    k = screen_scale()
    plt.rcParams["toolbar"] = "None"          # 아래 도구 막대(확대·저장 아이콘) 없앰
    fig, ax = plt.subplots(figsize=(10, 6), constrained_layout=True)
    # Tk 화면 배율을 1 로 고정한다 — 배율이 섞이면 그림이 창보다 커져 오른쪽·아래가 잘린다
    # (matplotlib 3.5 TkAgg 가 창이 나타날 때 이 값을 읽는다). 대신 글자·선을 k 배로 키운다.
    try:
        fig.canvas.get_tk_widget().tk.call("tk", "scaling", 96 / 72)
    except Exception:  # noqa: BLE001
        pass
    fig.canvas.manager.set_window_title(title)
    style_axes(ax, 15 * k)
    (l_cmd,) = ax.plot([], [], color=C_CMD, lw=2.8 * k, drawstyle="steps-post", label="명령 속도")
    (l_meas,) = ax.plot([], [], color=C_MEAS, lw=2.4 * k, label="실제 속도 (엔코더)")
    ax.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), ncol=2, frameon=False,
              fontsize=14 * k)
    note = ax.text(0.99, 0.97, "", transform=ax.transAxes, ha="right", va="top",
                   fontsize=13 * k, color="#C00000")
    value = ax.text(0.99, 1.02, "", transform=ax.transAxes, ha="right", va="bottom",
                    fontsize=14 * k, color="#444444")
    place(fig, START_VIEW)
    bind_keys(fig)
    return fig, ax, l_cmd, l_meas, note, value


def save_run(rows, kind, title_time):
    """rows = [(t, cmd, meas)] → CSV + PNG."""
    os.makedirs(RUNS_DIR, exist_ok=True)
    base = os.path.join(RUNS_DIR, "live_%s_%s" % (title_time, kind))
    with open(base + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "cmd", "measured"])
        for t, c, m in rows:
            w.writerow(["%.3f" % t, "%.3f" % c, "%.4f" % m])
    fig, ax = plt.subplots(figsize=(9, 4.5), constrained_layout=True)
    style_axes(ax, 12)
    ax.plot([r[0] for r in rows], [r[1] for r in rows], color=C_CMD, lw=2.4,
            drawstyle="steps-post", label="명령 속도")
    ax.plot([r[0] for r in rows], [r[2] for r in rows], color=C_MEAS, lw=2.0, label="실제 속도 (엔코더)")
    ax.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), ncol=2, frameon=False, fontsize=12)
    ax.set_xlim(left=-PRE)                    # 0 = 출발 명령 순간 · 왼쪽 끝 -2초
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
        self.view_start = None   # 화면 시간축 0 = 이 회차 출발 명령 순간
        self.view_end = None     # 회차가 끝나면 그 시점에서 그래프를 멈춰 둔다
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
                    self.view_start = t
                    self.view_end = None
                self.last_nonzero = t

    def _odom(self, m):
        with self.lock:
            self.meas.append((time.monotonic(), m.twist.twist.linear.x))

    def cmd_at(self, t, times=None):
        """시각 t 의 명령. times = self.cmd 의 시각 목록(속도용).

        무선이 잠깐 늦은 것(다음 명령이 LATE 안에 옴)은 그대로 이어 그리고,
        정말 끊긴 것(다음 명령이 없음)만 마지막 명령 + CMD_HOLD 에서 0 으로 내린다.
        """
        if times is None:
            times = [c[0] for c in self.cmd]
        i = bisect.bisect_right(times, t) - 1
        if i < 0:
            return 0.0
        if t - times[i] > CMD_HOLD:
            if i + 1 < len(times):
                late = times[i + 1] - times[i] <= LATE           # 늦게라도 왔다 = 끊긴 게 아니다
            else:
                late = time.monotonic() - times[i] <= LATE       # 아직 모른다 — 잠깐 기다려 본다
            if not late:
                return 0.0
        return self.cmd[i][1]

    def maybe_finish_run(self):
        now = time.monotonic()
        with self.lock:
            if self.run_start is None or now - self.last_nonzero < RUN_END:
                return
            t_s, t_e = self.run_start - PRE, now
            self.run_start = None
            self.view_end = self.last_nonzero + 2.5   # 명령이 끊긴 뒤 2.5초(워치독 정지)까지 보이고 멈춤
            meas = [(t, v) for t, v in self.meas if t_s <= t <= t_e]
            cmds = [c for c in self.cmd if t_s <= c[0] <= t_e]
            times = [c[0] for c in self.cmd]
            rows = [(t - (t_s + PRE), self.cmd_at(t, times), v) for t, v in meas]
        nz = {round(c[1], 3) for c in cmds if c[1] != 0.0 or c[2] != 0.0}
        turn = any(c[2] != 0.0 for c in cmds)
        kind = "step" if len(nz) == 1 and not turn else "nav"
        if self.save and rows:
            save_run(rows, kind, time.strftime("%H%M%S"))

    def run(self, snap=None):
        fig, ax, l_cmd, l_meas, note, value = make_axes("명령 vs 실제 속도")
        arm_snapshot(fig, snap)

        def update(_):
            now = time.monotonic()
            with self.lock:
                cut = now - 120.0                     # 메모리는 2분치만 둔다 (보이는 회차는 남긴다)
                keep = self.view_start - PRE - 1 if self.view_start else now
                self.meas = [m for m in self.meas if m[0] > min(cut, keep)]
                self.cmd = [c for c in self.cmd if c[0] > min(cut, keep)]
                times = [c[0] for c in self.cmd]
                if self.view_start is None:
                    meas, cmdline, el = [], [], 0.0
                else:
                    t_hi = self.view_end if self.view_end else now
                    el = t_hi - self.view_start
                    # 주행 중 = 최근 WINDOW 초를 따라감 · 끝나면 0 부터 전체 (출발 계단~정지가 한 화면)
                    lo = -PRE if self.view_end else max(-PRE, el - WINDOW)
                    meas = [(t - self.view_start, v) for t, v in self.meas
                            if self.view_start + lo <= t <= t_hi]
                    ts = [lo + i * 0.02 for i in range(int((el - lo) / 0.02) + 1)]
                    cmdline = [(x, self.cmd_at(self.view_start + x, times)) for x in ts]
                last_meas = self.meas[-1] if self.meas else None
                cmd_now = self.cmd_at(now, times)
            l_meas.set_data([m[0] for m in meas], [m[1] for m in meas])
            l_cmd.set_data([c[0] for c in cmdline], [c[1] for c in cmdline])
            if self.view_end:
                ax.set_xlim(-PRE, max(WINDOW - PRE, el))
            else:
                ax.set_xlim(max(-PRE, el - WINDOW), max(WINDOW - PRE, el))
            if last_meas is None or now - last_meas[0] > 2.0:
                note.set_text("데이터 없음 — 젯슨 연결 확인 (핫스팟 · peers.sh)")
                value.set_text("")
            else:
                note.set_text("")
                value.set_text("명령 %.2f  ·  실제 %.2f m/s" % (cmd_now, last_meas[1]))
            self.maybe_finish_run()
            return l_cmd, l_meas, note, value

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
    fig, ax, l_cmd, l_meas, note, value = make_axes("다시 보기 — %s" % name)
    t_last = rows[-1][0]
    ax.set_xlim(-PRE, WINDOW - PRE)           # 0 = 출발 명령 순간 (저장 파일의 t 기준과 같다)
    note.set_text("다시 보기: %s" % name)
    arm_snapshot(fig, snap)
    note.set_color("#555555")
    start = time.monotonic()

    def update(_):
        t_now = min(-PRE + (time.monotonic() - start), t_last)   # 1배속, -2초부터, 끝나면 멈춤
        shown = [r for r in rows if -PRE <= r[0] <= t_now]
        if t_now >= t_last:
            ax.set_xlim(-PRE, max(WINDOW - PRE, t_last))          # 끝나면 전체
        else:
            ax.set_xlim(max(-PRE, t_now - WINDOW), max(WINDOW - PRE, t_now))
        l_cmd.set_data([r[0] for r in shown], [r[1] for r in shown])
        l_meas.set_data([r[0] for r in shown], [r[2] for r in shown])
        if shown:
            value.set_text("명령 %.2f  ·  실제 %.2f m/s" % (shown[-1][1], shown[-1][2]))
        return l_cmd, l_meas, value

    anim = FuncAnimation(fig, update, interval=50, blit=False)  # noqa: F841
    plt.show()
    return 0


def main():
    global START_VIEW, WINDOW
    ap = argparse.ArgumentParser()
    ap.add_argument("--replay", help="저장된 회차 CSV 를 다시 그린다")
    ap.add_argument("--no-save", action="store_true", help="실시간이지만 회차 저장 안 함")
    ap.add_argument("--window", type=float, default=WINDOW, help="보이는 시간 폭 [s] (기본 7)")
    ap.add_argument("--view", choices=("full", "half"), default="full",
                    help="시작 화면: full = 그래프만 가득(기본) · half = 오른쪽 절반(RViz 와 나눠 보기)")
    ap.add_argument("--snapshot", nargs=2, metavar=("PNG", "SEC"),
                    help="시험용: SEC 초 뒤 화면을 PNG 로 저장하고 끝낸다")
    a = ap.parse_args()
    START_VIEW = a.view
    WINDOW = a.window
    snap = (a.snapshot[0], float(a.snapshot[1])) if a.snapshot else None
    if a.replay:
        return replay(a.replay, snap)
    Live(save=not a.no_save).run(snap)
    return 0


if __name__ == "__main__":
    sys.exit(main())
