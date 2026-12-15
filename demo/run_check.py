#!/usr/bin/env python3
"""주행 1회 판정 — 라이다로 잰 실제 이동 vs 엔코더 거리 + 바퀴별 PWM. 듣기만 한다 (명령을 보내지 않는다).

사용 (젯슨): agent 와 라이다(fix_lidar.sh)를 켠 뒤  python3 -u ~/demo/run_check.py  → "준비" 가 나오면
    다른 터미널에서 demo_arm.py go 를 8초쯤. 로봇은 평평한 벽을 똑바로 보고 4 m 이상 띄워 둔다.
엔코더/실제 0.95~1.05 = 정상 · 0.9 미만 = 엔코더가 일부를 놓친다. (가짜 데이터로만 시험 · 실기 미시험)
"""
import rclpy,math,time,re,statistics as st
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data as q
B=.859; rclpy.init(); n=rclpy.create_node("run_watch"); pose=[]; front=[]; pwm=[]
def od(m):
    p=m.pose.pose; pose.append((time.time(),p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w),m.twist.twist.linear.x))
def sc(m):
    v=[r*math.cos(a) for i,r in enumerate(m.ranges) for a in [math.remainder(m.angle_min+i*m.angle_increment,2*math.pi)] if abs(a)<math.radians(4) and math.isfinite(r) and r>.15]
    if len(v)>=5: front.append((time.time(),st.median(v)))
def info(m):
    g=re.search(r"applied_pwm=([-\d,]+)",m.data)
    if g and g.group(1)!="0,0,0,0": pwm.append(g.group(1)); print(time.strftime("%H:%M:%S"),"PWM FL,RL,FR,RR =",g.group(1),flush=True)
n.create_subscription(Odometry,"/odom",od,q); n.create_subscription(LaserScan,"/scan",sc,q); n.create_subscription(String,"/firmware/info",info,q)
def spin(s):
    e=time.time()+s
    while time.time()<e: rclpy.spin_once(n,timeout_sec=.02)
spin(4); print("준비: odom %d · 정면 %s"%(len(pose),"%.2f m"%front[-1][1] if front else "없음"),flush=True)
t0=time.time(); start=None
while time.time()-t0<540:
    spin(.3)
    mv=[p for p in pose if abs(p[4])>.03]
    if mv and start is None and pose[-1][4]>.03: start=mv[-1][0]
    if start and all(abs(p[4])<.003 for p in pose if p[0]>time.time()-2): break
    if start is None: pose[:]=pose[-400:]; front[:]=front[-80:]
if not start: print("주행 없음"); raise SystemExit(1)
end=max(p[0] for p in pose if abs(p[4])>.003)
L=R=0.
for a,b in zip(pose,pose[1:]):
    if b[0]<start-2: continue
    d=math.remainder(b[3]-a[3],2*math.pi); h=a[3]+d/2; v=(b[1]-a[1])*math.cos(h)+(b[2]-a[2])*math.sin(h); L+=v-d*B/2; R+=v+d*B/2
f0=[v for t,v in front if start-3<t<start-.8]; f1=[v for t,v in front if t>end+.3]
mid=[p[4] for p in pose if start+1.5<p[0]<end-1.3]
print("엔코더: 왼 %.3f · 오 %.3f · 평균 %.3f m"%(L,R,(L+R)/2)); print("정속 구간 평균 속도 %.3f m/s"%(sum(mid)/len(mid)) if mid else "정속 구간 없음")
if f0 and f1:
    real=st.median(f0)-st.median(f1); print("라이다: 정면 %.3f → %.3f m · 실제 이동 %.3f m · 엔코더/실제 = %.2f"%(st.median(f0),st.median(f1),real,(L+R)/2/real if real>.05 else float("nan")))
else: print("라이다 정면 값 부족",len(f0),len(f1))
print("바퀴별 PWM 표본:",pwm or "없음",flush=True)
