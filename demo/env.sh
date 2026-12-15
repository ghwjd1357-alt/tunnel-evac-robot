# env.sh — 데모 스크립트가 공통으로 읽는 환경 (직접 실행하지 않는다. 다른 스크립트가 source 한다)
#
# 하는 일
#   1) ROS 2 Humble + 작업공간 설정을 불러온다 (새 터미널에서 바로 써도 되게)
#   2) peers.xml 이 있으면 Fast DDS 가 그 IP 들을 직접 찾아가게 한다 (핫스팟 대비 — peers.sh 참고)
#   3) 경로 이름을 한곳에 모은다

# ROS 설정 (setup.bash 는 정의 안 된 변수를 읽어서 set -u 보다 먼저 불러야 한다)
source /opt/ros/humble/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
# 젯슨의 agent(micro_ros_agent)는 따로 ~/uros_ws 에 있다 — 안 부르면 "Package not found"
[ -f "$HOME/uros_ws/install/local_setup.bash" ] && source "$HOME/uros_ws/install/local_setup.bash"

DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUNS_DIR="$HOME/demo_runs"          # 회차마다 저장되는 곳 (그래프 CSV·PNG, 주행 bag, 감시 기록)
MAP_DIR="$HOME/maps_demo"           # 지도 저장 위치
MAP_NAME="${MAP_NAME:-room}"        # 지도 이름 (바꾸려면 MAP_NAME=hall bash ...)
mkdir -p "$RUNS_DIR"

# 핫스팟에서 서로 못 찾을 때 쓰는 비상 설정 — peers.sh 로 만든다
if [ -f "$DEMO_DIR/peers.xml" ]; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$DEMO_DIR/peers.xml"
fi

if [ "${ROS_LOCALHOST_ONLY:-0}" = "1" ]; then
  echo "⚠ ROS_LOCALHOST_ONLY=1 이다 — 이 컴퓨터 밖(노트북↔젯슨)으로 토픽이 안 나간다. ~/.bashrc 를 확인"
fi
