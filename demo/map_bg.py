#!/usr/bin/env python3
"""노트북 화면 전용 배경 지도 — 저장해 둔 지도를 /map_bg 로 한 번 내보낸다 (demo_view.sh · replay.sh 가 부른다).

왜 있나
    slam_toolbox 위치추정은 최근 스캔 10개를 지도에 붙여서 /map 을 2초마다 다시 보낸다.
    위치가 조금 틀어지면 그 벽이 비스듬히 겹쳐 두 줄로 보인다 (12-15 복도 왕복 뒤 실제로 봤다).
    화면에는 저장해 둔 지도만 쓰면 벽이 항상 한 줄이다.
    🔴 화면만 바꾼다. 로봇의 위치추정·Nav2 는 원래대로 젯슨의 지도를 쓴다 — 위치 오차가 없어지는 것은 아니다.

지도 파일 = demo/map_bg/room.{pgm,yaml} (만드는 법: python3 map_bg.py --make <저장한 지도.yaml>)
    🔴 복도 지도를 새로 만들면 이것도 다시 만든다.
"""
import os
import sys

import numpy as np
import yaml
from PIL import Image

HERE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "map_bg")
# 화면에 남길 범위 [m] — 밖은 '모름'(회색)으로 지운다. 문·계단 쪽으로 라이다가 멀리 본 부채꼴 줄무늬를 없애려는 것
KEEP_X, KEEP_Y = (-4.2, 21.4), (-2.4, 1.35)


def make(src_yaml):
    info = yaml.safe_load(open(src_yaml))
    img = np.array(Image.open(os.path.join(os.path.dirname(src_yaml), info["image"])))
    h, w = img.shape
    res, (ox, oy, _) = info["resolution"], info["origin"]
    x = ox + (np.arange(w) + 0.5) * res
    y = oy + (h - 1 - np.arange(h) + 0.5) * res
    out = img.copy()
    out[(y < KEEP_Y[0]) | (y > KEEP_Y[1]), :] = 205
    out[:, (x < KEEP_X[0]) | (x > KEEP_X[1])] = 205
    os.makedirs(HERE, exist_ok=True)
    Image.fromarray(out).save(os.path.join(HERE, "room.pgm"))
    info["image"] = "room.pgm"
    yaml.safe_dump(info, open(os.path.join(HERE, "room.yaml"), "w"))
    print("배경 지도 저장: %s (지운 칸 %d / %d)" % (HERE, int((out != img).sum()), img.size))


def publish():
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    info = yaml.safe_load(open(os.path.join(HERE, "room.yaml")))
    img = np.flipud(np.array(Image.open(os.path.join(HERE, info["image"]))))
    data = np.full(img.shape, -1, dtype=np.int8)
    data[img >= 250] = 0
    data[img <= 50] = 100
    rclpy.init()
    node = rclpy.create_node("demo_map_bg")
    pub = node.create_publisher(OccupancyGrid, "/map_bg", QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    m = OccupancyGrid()
    m.header.frame_id = "map"
    m.info.resolution = float(info["resolution"])
    m.info.height, m.info.width = img.shape
    m.info.origin.position.x, m.info.origin.position.y = map(float, info["origin"][:2])
    m.info.origin.orientation.w = 1.0
    m.data = data.flatten().tolist()
    pub.publish(m)
    try:
        rclpy.spin(node)      # 늦게 뜬 RViz 도 받아 가게 계속 떠 있는다
    except BaseException:     # noqa: BLE001 — Ctrl+C·종료 신호
        pass


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--make":
        make(sys.argv[2])
    else:
        publish()
