# 시연 명령 카드 — 텀프로젝트 12-17 (원본 펌웨어 · 복도)

> **시연 날엔 `RUNSHEET.md`(시간별 진행표) 한 장을 보고**, 이 파일은 설명·문제 해결용으로 본다.

> 명령은 **한 블록에 한 줄**만 둔다 (붙여넣기가 줄마다 공백을 붙여 쪼개지는 문제 때문).
> 젯슨 명령은 `ssh` 로 접속한 젯슨 터미널에서, 노트북 명령은 노트북 터미널에서 친다.
> 🔴 로봇이 움직이는 동안 E-stop 담당이 버튼을 잡고 있는다.
>
> **노트북 두 대**: 사용자 노트북 = ssh 로 젯슨에 명령만 친다 (화면은 안 띄운다 — 띄우면 핫스팟 데이터가 두 배).
> 팀원 노트북(Ubuntu + ROS 2 Humble) = `demo_view.sh` 로 그래프·RViz 만 보여 준다.

## 00. 팀원 노트북 준비 (오늘, 학교망에서)

**Ubuntu 22.04 + ROS 2 Humble(desktop)** 이 있어야 한다 (RViz 포함 확인 = 아래 `which rviz2`). 나머지는:
```
sudo apt install python3-matplotlib python3-tk fonts-noto-cjk
```
`demo` 폴더를 그 노트북 홈에 복사한다 (USB 또는 저장소 clone 후 `cp -r tunnel-evac-robot/demo ~/`). 그다음 그 노트북에서:
```
python3 -c "import rclpy, matplotlib, tkinter; print('ok')"
```
```
which rviz2
```
```
printenv ROS_DOMAIN_ID
```
`ROS_DOMAIN_ID` 는 젯슨과 **같아야** 한다 (둘 다 비어 있으면 0 으로 같다). 한글이 깨지면 `sudo apt install fonts-noto-cjk`.

## 0. 처음 한 번 — 묶음 복사 (노트북)

```
scp -r ~/ros2_ws/demo hanhan@jetson.local:~/
```
`jetson.local` 이 안 되면 젯슨에서 `hostname -I` 로 IP 를 보고 그 IP 로 친다. 노트북 `~/demo/host.conf` 의 주소도 같이 고친다.

## 1. 정비실 — 바퀴 띄우고 확인 (젯슨)

agent 만 따로 띄운다 (터미널 1):
```
bash ~/demo/agent.sh
```
🔴 **agent 가 뜬 뒤 Teensy 전원을 껐다 켠다** (E-stop 누른 채 5V DCDC `+단자`, 켠 뒤 약 9초 로봇을 건드리지 않는다). 펌웨어에 재연결이 없어서 **agent 를 새로 띄울 때마다** 해야 한다 — `map_start.sh` · `nav_start.sh` 도 agent 를 새로 띄우므로 똑같다.

터미널 2 — **바퀴 4개 엔코더부터** (E-stop 누른 채 바퀴를 띄우고 손으로 두 바퀴씩, 각각 약 700 mm 늘면 정상):
```
python3 ~/demo/wheels.py
```
점검 → 무장+스텝·워치독:
```
bash ~/demo/check.sh
```
```
python3 ~/demo/demo_arm.py go
```
3초쯤 뒤 **Ctrl+C** → `✅ 끊은 뒤 0.xx 초에 정지` 가 나오고 **왼쪽·오른쪽 거리가 비슷하면** 통과. 끝나면 터미널 1 의 agent 를 Ctrl+C 로 끈다.

## 2. 복도 — 지도 만들기 (젯슨)

출발점 바닥에 **위치·방향을 테이프로 표시**한다. 터미널 1:
```
bash ~/demo/map_start.sh
```
터미널 2 — 무장 후 키보드 운전 (천천히, 출발점으로 돌아온다):
```
python3 ~/demo/demo_arm.py
```
```
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.12 -p turn:=0.5
```
🔴 터미널 1 을 끄기 **전에** 저장:
```
bash ~/demo/map_save.sh
```
🟢 4개가 보이면 터미널 1 을 Ctrl+C.

## 3. 주행 스택 + 방치 시험 (젯슨 + 노트북)

로봇을 **테이프 자리, 같은 방향**에 놓는다. 젯슨 터미널 1:
```
bash ~/demo/nav_start.sh
```
🔴 **3분 안에** E-stop 누른 채 Teensy 전원을 껐다 켠다 (지도 만들기 `map_start.sh` 도 같다). 늦으면 실행이 중단된다.
젯슨 터미널 2 — 무장 → 감시 (켜 둔다):
```
python3 ~/demo/demo_arm.py
```
```
bash ~/demo/check.sh watch
```
**팀원 노트북** — 시연 화면:
```
bash ~/demo/demo_view.sh
```
그래프 창을 한 번 클릭한 뒤 **`1`** = 그래프만 화면 가득 (장면 3 · 시작 상태) · **`2`** = 왼쪽 RViz + 오른쪽 그래프 (장면 4).

🔴 화면에 `데이터 없음` 이면 젯슨과 팀원 노트북 **양쪽에서** (IP 는 각자 `hostname -I`):
```
bash ~/demo/peers.sh 젯슨IP 팀원노트북IP
```
그다음 젯슨 스택·노트북 화면을 **다시 켠다**. 그래도 안 되면 화면 없이 간다.

## 4. 시연 (젯슨 터미널 3)

**장면 3 — 스텝 응답 → 워치독** (앞 1.5 m 비움 · 팀원 노트북은 `1` 그래프만):
```
python3 ~/demo/demo_arm.py go
```
3초쯤 뒤 **Ctrl+C**. 무장은 유지된다 → 바로 다음 장면.

**장면 4 — 목표 주행 + 사람 피하기** (사람은 복도 **한쪽 벽 가까이** · 팀원 노트북 `2` 나눠 보기):
```
bash ~/demo/goal.sh 3
```
안 움직이면 같은 명령 한 번 더 (첫 목표 유실 — 예약 76).

**장면 5 — E-stop** → 담당자가 누른다. 끝.

## 5. 문제가 생기면

| 증상 (`check.sh watch` 🔴) | 명령 (젯슨) |
|---|---|
| 라이다 멈춤 | `bash ~/demo/fix_lidar.sh` |
| 실제 속도가 0.137 쯤(3/4) · "한쪽이 덜 세어졌다" | 엔코더 선. E-stop → `wheels.py` 로 안 세어지는 바퀴 찾기 → 전원 끄고 선 다시 꽂기 (12-15 실제로 겪음) |
| Teensy LED 가 빠르게 깜빡이고 토픽이 없음 | IMU 선(SDA 18 · SCL 19 · 3.3V · GND). 전원 끄고 다시 꽂기 (12-15 실제로 겪음) |
| `odom` 이 6~10 Hz 로 느림 | 주행 중 IMU 가 빠진 것 — 위와 같다 |
| Teensy 는 보이는데 토픽이 없음 (LED 깜빡임 없음) | agent 가 떠 있는 상태에서 Teensy 전원만 껐다 켠다 |
| 무장 아님 / Teensy 재부팅 | `python3 ~/demo/demo_arm.py` |
| 위치추정 멈춤 | 터미널 1 Ctrl+C → 로봇을 테이프 자리로 → `bash ~/demo/nav_start.sh` |
| 사람을 못 피하고 선다 | 터미널 1 Ctrl+C → `bash ~/demo/nav_start.sh wide` (여유 반경 0.9→0.5 m) |

## 6. 다시 보여 주기 (팀원 노트북 — `host.conf` 의 젯슨 주소를 먼저 맞춘다)

```
bash ~/demo/replay.sh step
```
```
bash ~/demo/replay.sh nav
```
```
bash ~/demo/replay.sh list
```
젯슨 기록 가져오기 (`nav` 는 처음에 자동으로 한다):
```
bash ~/demo/replay.sh fetch
```

## 파일

| 파일 | 어디서 | 하는 일 |
|---|---|---|
| `check.sh` · `check.py` | 젯슨 | 점검 / `watch` = 5초마다 감시 (기록 `~/demo_runs/watch_*.log`) |
| `map_start.sh` · `map_save.sh` | 젯슨 | 지도 제작 · 저장(4파일 확인) → `~/maps_demo/room.*` |
| `nav_start.sh` (+`wide`) · `nav2_wide.yaml` | 젯슨 | 주행 스택 기동 (Nav2 = `nav2_params_real_db.yaml`, 예비 = 여유 반경 0.5) |
| `agent.sh` · `wheels.py` | 젯슨 | Teensy 연결만 따로 · 바퀴 4개 엔코더 손 점검 |
| `run_check.py` | 젯슨 | 주행 1회 판정 — 라이다로 잰 실제 거리 vs 엔코더 + 바퀴별 PWM |
| `demo_arm.py` | 젯슨 | 무장 / `go` (0.20 m/s, 회차 `step_*.csv` 저장) / `off` |
| `goal.sh` · `goal_ahead.py` | 젯슨 | 정면 N m 목표 + 자동 녹화 `~/demo_runs/nav_*/` |
| `fix_lidar.sh` | 젯슨 | 라이다만 재기동 |
| `peers.sh` | 양쪽 | 핫스팟 비상 설정 (상대 IP 직접 지정) |
| `demo_view.sh` · `live_plot.py` · `demo.rviz` | 노트북 | 시연 화면 + 회차 자동 저장 `~/demo_runs/live_*` |
| `replay.sh` · `host.conf` | 노트북 | 다시 보기 · 젯슨 기록 가져오기 |
| `env.sh` | 양쪽 | 공통 환경 (직접 실행 안 함) |

출처: 무장 절차 = `docs/REAL_ROBOT_VALUES.md §1-f` · 라이다 재기동 = `src/tunnel_bringup/config/lidar_standalone.yaml` ·
지도 저장 타입 = `REAL_ROBOT_VALUES §1-l-2` · 사람 31 m 우회 = `REAL_ROBOT_VALUES §1-n-5`.
노트북 가짜 환경 시험(12-16): 점검 · 무장 · 스텝/워치독 · 회차 저장 · RViz · 다시 보기 · Ctrl+C 종료 ·
화면 크기 일치(1920 · 2560 HiDPI) 확인. 
실기 시험(12-15): 점검 · 무장 · 스텝/워치독 정지 · 라이다 단독 10 Hz · 팀원 노트북 그래프(핫스팟 3대) 확인. 지도 · Nav2 주행은 **미시험.**
