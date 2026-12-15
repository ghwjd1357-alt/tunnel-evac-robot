#!/usr/bin/env python3
"""바퀴 4개 엔코더 점검 — 듣기만 한다 (명령을 보내지 않는다).

사용 (젯슨, agent 연결 뒤):  python3 ~/demo/wheels.py
    🔴 E-stop 을 누른 채 바퀴를 띄우고 하나씩 손으로 두 바퀴 돌린다 → 누적이 약 700 mm 늘면 정상.
    0.5초마다 왼쪽합/오른쪽합(앞+뒤 바퀴, mm)을 찍는다. 움직인 뒤 30초 조용하거나 5분이 지나면 끝난다.
    Teensy 를 껐다 켜면 위치가 0 으로 돌아가 큰 숫자가 한 번 찍힌다 — 무시한다.
"""
import rclpy, math, time
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as q
B=0.859; rclpy.init(); n=rclpy.create_node("wiggle"); s={"p":None,"L":0.,"R":0.,"c":0}
def cb(m):
    s["c"]+=1; p=m.pose.pose; y=2*math.atan2(p.orientation.z,p.orientation.w); c=(p.position.x,p.position.y,y); o=s["p"]; s["p"]=c
    if o is None: return
    d=math.atan2(math.sin(y-o[2]),math.cos(y-o[2])); h=o[2]+d/2; v=(c[0]-o[0])*math.cos(h)+(c[1]-o[1])*math.sin(h)
    s["L"]+=2*(v-d*B/2); s["R"]+=2*(v+d*B/2)
n.create_subscription(Odometry,"/odom",cb,q)
t0=time.time(); last=0; tot=0; k=0; cnt=0
while time.time()-t0<300:
    e=time.time()+.5
    while time.time()<e: rclpy.spin_once(n,timeout_sec=.02)
    k+=1; cnt+=s["c"]
    if k==10: print("odom %.1f Hz"%(cnt/5),flush=True)
    if abs(s["L"])+abs(s["R"])>.001:
        tot+=s["R"]; last=time.time(); print(time.strftime("%H:%M:%S"),"왼 %+.0f 오 %+.0f mm (오른쪽 누적 %+.0f)"%(1000*s["L"],1000*s["R"],1000*tot),flush=True)
    s["L"]=s["R"]=0.; s["c"]=0
    if last and time.time()-last>30: break
print("끝",flush=True)
