"""세션93: 회차 내내 횡단보도(crosswalk) 처리 시간과 궤적 주기를 기록(읽기만, 컨테이너 python3 로 돈다)
- 사용자 결정(세션90f K1): 보차 혼용 태그는 그대로 두고, 처리 시간 150 ms 넘음·궤적 5 Hz 밑을 시각·자리·시나리오와 함께 표로
- 받는 것: behavior_velocity_planner 의 crosswalk 처리 시간(processing_time_ms, Float64Stamped), behavior_velocity_planner 전체 처리 시간,
  /planning/trajectory(받을 때마다 한 줄), 자차 자세 /localization/kinematic_state(가장 최근 값을 줄마다 붙임)
- 출력 CSV: stamp,wall,kind,val,ego_x,ego_y,ego_v
  kind = cw(ms) / bvp(ms) / traj(val = 앞 궤적과 사이 s, 헤더 시각)
  stamp 는 메시지 헤더 시각(심 시각, 객체 기록 s90c_obj_log.py 와 같은 기준). 처리 시간 메시지 헤더가 0 이면 노드 시계
- 주기는 평가 때 traj 줄에서 1 s 창으로 셈(s93_cw_table.py)
사용: python3 s93_cw_watch.py --out <csv>"""
import argparse, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from autoware_planning_msgs.msg import Trajectory
from rosidl_runtime_py.utilities import get_message

BVP = "/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/debug"
ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True)
ap.add_argument("--cw", default=BVP + "/crosswalk/processing_time_ms"); ap.add_argument("--bvp", default=BVP + "/processing_time_ms")
ap.add_argument("--traj", default="/planning/trajectory")
a = ap.parse_args()


class W(Node):
    def __init__(s):
        super().__init__("s93_cw_watch")
        s.f = open(a.out, "w", buffering=1); s.f.write("stamp,wall,kind,val,ego_x,ego_y,ego_v\n"); s.ego = (0.0, 0.0, 0.0); s.lt = None
        q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        s.create_subscription(Odometry, "/localization/kinematic_state", s.on_odom, 10)
        s.create_subscription(Trajectory, a.traj, s.on_traj, q)
        s.subs = {}; s.create_timer(2.0, s.find)

    def find(s):   # 처리 시간 토픽은 모듈이 뜬 뒤에 생김 -> 2 s 마다 찾음
        types = dict(s.get_topic_names_and_types())
        for kind, t in (("cw", a.cw), ("bvp", a.bvp)):
            if kind in s.subs or t not in types: continue
            q = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
            s.subs[kind] = s.create_subscription(get_message(types[t][0]), t, (lambda k: lambda m: s.on_pt(k, m))(kind), q)

    def now(s):
        return s.get_clock().now().nanoseconds * 1e-9

    def row(s, st, kind, val):
        x, y, v = s.ego; s.f.write(f"{st:.3f},{time.time():.3f},{kind},{val:.3f},{x:.2f},{y:.2f},{v:.2f}\n")

    def on_odom(s, m):
        p = m.pose.pose.position; s.ego = (p.x, p.y, m.twist.twist.linear.x)

    def on_pt(s, kind, m):
        st = m.stamp.sec + m.stamp.nanosec * 1e-9
        s.row(st if st > 0 else s.now(), kind, m.data)

    def on_traj(s, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if st <= 0: st = s.now()
        s.row(st, "traj", (st - s.lt) if s.lt else 0.0); s.lt = st


rclpy.init(); n = W()
try:
    rclpy.spin(n)
except (KeyboardInterrupt, Exception):
    pass
n.f.close()
