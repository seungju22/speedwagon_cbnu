"""세션90c 2: s90b_obj_log.py 사본 + 계획 모듈별 까닭(/planning/planning_factors/<모듈>, autoware_internal_planning_msgs/PlanningFactorArray) 기록
  kind=pfactor: i = 모듈(토픽 끝 이름), label = behavior 번호(3 STOP, 2 SLOW_DOWN), x,y = 첫 control point, dx = distance, dy = velocity, dz = safety factor 수,
  n_pts = 그중 POINTCLOUD 수, by = 그중 OBJECT 수, bx = detail(40자). 토픽마다 2Hz 로 줄이고 factor 가 빈 것은 안 씀
(s90b 원문) 세션90b 2b: 주행 중 객체 기록(컨테이너 python3 로 돈다). 짧은 주행에서 멈춘 까닭(앞에 무엇이 있었나)을 보려고 씀
- 클러스터: /perception/object_recognition/detection/clustering/clusters(tier4_perception_msgs/DetectedObjectsWithFeature, base_link)
  물체마다 점 수(feature.cluster width x height), 점들의 base_link 가운데·크기(최대-최소) -> 자차 자세(/localization/kinematic_state, map)로 지도 좌표
- 최종 객체: /perception/object_recognition/objects(autoware_perception_msgs/PredictedObjects, map) 자리·크기·라벨
- --hz(기본 2) 로 줄여 씀. 자차 자세도 한 줄씩(kind=ego)
- 계획이 속도를 줄이거나 세운 까닭: /api/planning/velocity_factors(autoware_adapi_v1_msgs/VelocityFactorArray) 를 kind=vfactor 로(label 칸 = behavior, n_pts 칸 = status, dx 칸 = distance, i 칸 = detail). 세션90b C 1차에서 멈춘 까닭이 객체가 아니어서 더함
출력 CSV: stamp,kind,i,x,y,z,dx,dy,dz,n_pts,label,bx,by,ego_x,ego_y,ego_yaw,ego_v  (bx,by = base_link 앞·왼쪽 거리, 클러스터만)
사용: python3 s90b_obj_log.py --out <csv> [--hz 2]"""
import argparse, math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs_py import point_cloud2 as pc2
from tier4_perception_msgs.msg import DetectedObjectsWithFeature
from autoware_perception_msgs.msg import PredictedObjects
from autoware_adapi_v1_msgs.msg import VelocityFactorArray
from autoware_internal_planning_msgs.msg import PlanningFactorArray
PF = "avoidance_by_lane_change behavior_path_planner bidirectional_traffic blind_spot crosswalk detection_area dynamic_obstacle_avoidance dynamic_obstacle_stop goal_planner intersection intersection_collision_checker intersection_occlusion lane_change_left lane_change_right merge_from_private motion_velocity_planner no_drivable_lane no_stopping_area obstacle_cruise obstacle_cruise_planner obstacle_slow_down obstacle_stop obstacle_stop_planner occlusion_spot out_of_lane rear_collision_checker road_user_stop roundabout run_out side_shift start_planner static_obstacle_avoidance stop_line surround_obstacle_checker traffic_light virtual_traffic_light walkway".split()  # 1.9.0 컨테이너 ros2 topic list(세션90c)
ap = argparse.ArgumentParser(); ap.add_argument("--out", required=True); ap.add_argument("--hz", type=float, default=2.0)
ap.add_argument("--clusters", default="/perception/object_recognition/detection/clustering/clusters"); ap.add_argument("--objects", default="/perception/object_recognition/objects")
a = ap.parse_args()


class Log(Node):
    def __init__(s):
        super().__init__("s90c_obj_log")
        s.ego = None; s.last = {"c": -1e9, "o": -1e9, "v": -1e9}; s.f = open(a.out, "w")
        s.f.write("stamp,kind,i,x,y,z,dx,dy,dz,n_pts,label,bx,by,ego_x,ego_y,ego_yaw,ego_v\n")
        s.create_subscription(Odometry, "/localization/kinematic_state", s.on_odom, 10)
        s.create_subscription(DetectedObjectsWithFeature, a.clusters, s.on_cl, qos_profile_sensor_data)
        s.create_subscription(PredictedObjects, a.objects, s.on_obj, 10)
        s.create_subscription(VelocityFactorArray, "/api/planning/velocity_factors", s.on_vf, 10)
        for mname in PF:
            s.last["p_" + mname] = -1e9; s.create_subscription(PlanningFactorArray, "/planning/planning_factors/" + mname, lambda m, mn=mname: s.on_pf(m, mn), 10)

    def e(s):
        return "%.3f,%.3f,%.4f,%.3f" % s.ego if s.ego else ",,,"

    def on_odom(s, m):
        p = m.pose.pose; q = p.orientation
        s.ego = (p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), m.twist.twist.linear.x)

    def ok(s, k, st):
        if st - s.last[k] < 1.0 / a.hz: return False
        s.last[k] = st; return True

    def on_cl(s, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if s.ego is None or not s.ok("c", st): return
        ex, ey, eh, ev = s.ego; c, si = math.cos(eh), math.sin(eh)
        s.f.write("%.3f,ego,0,%.3f,%.3f,0,,,,,,,,%s\n" % (st, ex, ey, s.e()))
        for i, fo in enumerate(m.feature_objects):
            cl = fo.feature.cluster; n = cl.width * cl.height
            if n == 0: continue
            pts = list(pc2.read_points(cl, field_names=("x", "y", "z"), skip_nans=True))
            xs = [p[0] for p in pts]; ys = [p[1] for p in pts]; zs = [p[2] for p in pts]
            bx, by = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
            mx, my = ex + bx * c - by * si, ey + bx * si + by * c
            s.f.write("%.3f,cluster,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,,%.3f,%.3f,%s\n" % (st, i, mx, my, (min(zs) + max(zs)) / 2, max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs), n, bx, by, s.e()))
        s.f.flush()

    def on_obj(s, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not s.ok("o", st): return
        for i, o in enumerate(m.objects):
            p = o.kinematics.initial_pose_with_covariance.pose.position; d = o.shape.dimensions
            lab = max(o.classification, key=lambda c_: c_.probability).label if o.classification else -1
            s.f.write("%.3f,object,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,,%d,,,%s\n" % (st, i, p.x, p.y, p.z, d.x, d.y, d.z, lab, s.e()))
        s.f.flush()

    def on_vf(s, m):
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not s.ok("v", st): return
        for f in m.factors:
            p = f.pose.position; det = str(getattr(f, "detail", "")).replace(",", ";")[:60]
            s.f.write("%.3f,vfactor,%s,%.3f,%.3f,0,%.2f,,,%d,%s,,,%s\n" % (st, det, p.x, p.y, f.distance, f.status, f.behavior, s.e()))
        s.f.flush()


    def on_pf(s, m, mn):
        if not m.factors: return
        st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not s.ok("p_" + mn, st): return
        for f in m.factors:
            cp = f.control_points[0] if f.control_points else None; sf = f.safety_factors.factors
            npc = sum(1 for x in sf if x.type == 1); nob = sum(1 for x in sf if x.type == 2); det = str(f.detail).replace(",", ";").replace("\n", " ")[:40]
            s.f.write("%.3f,pfactor,%s,%.3f,%.3f,0,%.2f,%.2f,%d,%d,%d,%s,%d,%s\n" % (st, mn, cp.pose.position.x if cp else 0, cp.pose.position.y if cp else 0, cp.distance if cp else -1, cp.velocity if cp else -1, len(sf), npc, f.behavior, det, nob, s.e()))
        s.f.flush()


rclpy.init(); n = Log()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
n.f.close()
