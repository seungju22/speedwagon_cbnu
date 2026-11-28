"""세션97 A1c: 경로 추종을 'Autoware 계획 궤적 기준'으로 재기 위한 기록기(읽기만, 컨테이너 python3 로 돈다)
- 96c 판단 4 사용자 결정: 가운데 선 기준(지금 것)과 함께 '계획 궤적 기준 옆 벗어남'(차가 계획한 길을 얼마나 잘 따랐는지)을 같이 적음
- 받는 것: /planning/trajectory(BEST_EFFORT, s93_cw_watch.py 와 같음), /localization/kinematic_state(base_link 자세, 정답 측위)
- 자세 메시지 HZ(기본 10)번마다 한 줄: 가장 최근 궤적 점들(base_link 자세)을 이은 꺾은선까지 자차 base_link 의 옆 거리(부호: 진행 방향 왼쪽 +)
  궤적 점이 2개 밑이면 dev 비움. traj_age = 지금 자세 시각 - 궤적 헤더 시각
- 출력 CSV: stamp,wall,x,y,yaw,v,dev,seg_i,traj_age,n_pts
사용: python3 s97_traj_dev.py --out <csv> [--hz 10]"""
import argparse, math, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from autoware_planning_msgs.msg import Trajectory

ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--hz", type=float, default=10.0)
ap.add_argument("--traj", default="/planning/trajectory")   # 첫 회차 s97L1_cl 에서 /planning/scenario_planning/trajectory(RELIABLE 구독)는 0줄. cw_watch 가 받는 토픽·QoS 로 바꿈
a = ap.parse_args()


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class W(Node):
    def __init__(s):
        super().__init__("s97_traj_dev")
        s.f = open(a.out, "w", buffering=1); s.f.write("stamp,wall,x,y,yaw,v,dev,seg_i,traj_age,n_pts\n")
        s.pts = []; s.tst = None; s.last = 0.0
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        s.create_subscription(Trajectory, a.traj, s.on_traj, q)
        s.create_subscription(Odometry, "/localization/kinematic_state", s.on_odom, 10)

    def on_traj(s, m):
        s.pts = [(p.pose.position.x, p.pose.position.y) for p in m.points]
        s.tst = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_odom(s, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if st - s.last < 1.0 / a.hz: return
        s.last = st
        p = m.pose.pose.position; x, y = p.x, p.y; yw = yaw_of(m.pose.pose.orientation); v = m.twist.twist.linear.x
        dev = ""; si = ""; n = len(s.pts)
        if n >= 2:
            best = None
            for i in range(n - 1):
                (x0, y0), (x1, y1) = s.pts[i], s.pts[i + 1]
                dx, dy = x1 - x0, y1 - y0; L2 = dx * dx + dy * dy
                if L2 < 1e-8: continue
                t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
                px, py = x0 + t * dx, y0 + t * dy; d = math.hypot(x - px, y - py)
                if best is None or d < best[0]:
                    sgn = 1.0 if (dx * (y - y0) - dy * (x - x0)) >= 0 else -1.0
                    best = (d, sgn * d, i)
            if best: dev = f"{best[1]:.3f}"; si = str(best[2])
        age = f"{st - s.tst:.3f}" if s.tst else ""
        s.f.write(f"{st:.3f},{time.time():.3f},{x:.3f},{y:.3f},{yw:.4f},{v:.3f},{dev},{si},{age},{n}\n")


rclpy.init(); n = W()
try:
    rclpy.spin(n)
except (KeyboardInterrupt, Exception):
    pass
n.f.close()
