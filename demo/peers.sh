#!/usr/bin/env bash
# peers.sh — 핫스팟에서 노트북↔젯슨이 서로 토픽을 못 볼 때 쓰는 비상 설정
#
# 왜: ROS 2(Fast DDS)는 '여기 누구 있어요?'를 멀티캐스트로 외쳐 상대를 찾는다.
#     일부 폰 핫스팟은 이 멀티캐스트를 막아서, 같은 와이파이인데도 서로 안 보인다.
#     그럴 때 상대 IP 를 직접 적어 주면 그쪽으로 바로 찾아간다.
#
#   bash ~/demo/peers.sh <젯슨IP> <노트북IP>   → ~/demo/peers.xml 생성
#   bash ~/demo/peers.sh off                    → 삭제 (원래대로)
#
# 🔴 노트북·젯슨 **양쪽 모두** 같은 명령을 치고, 이미 떠 있는 ROS 프로그램(스택·화면)을 전부 다시 켠다.
#    IP 는 각자 `hostname -I` 로 본다 (핫스팟이면 보통 172.20.10.x).
DIR="$(cd "$(dirname "$0")" && pwd)"
if [ "${1:-}" = "off" ]; then rm -f "$DIR/peers.xml"; echo "peers.xml 삭제"; exit 0; fi
[ $# -ge 2 ] || { sed -n '2,14p' "$0"; exit 2; }
{
  echo '<?xml version="1.0" encoding="UTF-8" ?>'
  echo '<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">'
  echo '  <participant profile_name="demo_peers" is_default_profile="true">'
  echo '    <rtps><builtin><initialPeersList>'
  for ip in "$@"; do
    echo "      <locator><udpv4><address>$ip</address></udpv4></locator>"
  done
  echo '    </initialPeersList></builtin></rtps>'
  echo '  </participant>'
  echo '</profiles>'
} > "$DIR/peers.xml"
echo "peers.xml 생성 ($*) — 이제 ROS 프로그램을 전부 다시 켠다"
