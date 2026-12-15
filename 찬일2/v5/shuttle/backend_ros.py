"""Autoware AD API 백엔드 (loop8 의 경로 설정·자율주행 전환 코드를 그대로 옮김).

쓰는 것
  서비스  /api/routing/set_route_points, change_route_points, clear_route
          /api/operation_mode/change_to_autonomous, change_to_stop
  토픽    /api/routing/state, /api/operation_mode/state, /localization/kinematic_state
          /perception/object_recognition/objects (유턴 판단용, SHUTTLE_OBJECTS_TOPIC 으로 바꿈)

제어(성주) 와의 연결 (INTERFACE.md)
  받음  /shuttle/safety/state        std_msgs/String  "CRUISE" 또는 {"state": "HOLD", "reason": "보행자"}
        /api/planning/velocity_factors              Autoware 가 차를 세운 이유 (횡단보도·장애물 등)
  보냄  /shuttle/judgement/hold      std_msgs/String  {"hold": true, "reason": "uturn:library_corner"} (latched)
유턴 대기(set_hold) 방법 SHUTTLE_HOLD_VIA
  auto (기본): 제어가 살아 있으면(상태 토픽이 2초 안에 왔고 hold 토픽을 구독 중) 제어에 속도 0 요청, 아니면 정지 모드
  control / stop: 하나로 고정
"""
import math
import os
import threading
import time

from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import json

from geometry_msgs.msg import Pose
from std_msgs.msg import String
from nav_msgs.msg import Odometry
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute, SetRoutePoints
from autoware_adapi_v1_msgs.msg import RouteState, OperationModeState

try:
    from autoware_perception_msgs.msg import PredictedObjects
except ImportError:          # 옛 이름 (Autoware 2023 이전)
    try:
        from autoware_auto_perception_msgs.msg import PredictedObjects
    except ImportError:
        PredictedObjects = None

try:
    from autoware_adapi_v1_msgs.msg import VelocityFactorArray, VelocityFactor
except ImportError:
    VelocityFactorArray = None

try:
    from autoware_planning_msgs.msg import Trajectory
except ImportError:
    try:
        from autoware_auto_planning_msgs.msg import Trajectory
    except ImportError:
        Trajectory = None

# 경로 계획 출력. 1.9.0 컨테이너는 /planning/scenario_planning/trajectory, 소스 빌드 main 은 /planning/trajectory
TRAJ_TOPICS = os.environ.get("SHUTTLE_TRAJ_TOPICS",
                             "/planning/scenario_planning/trajectory,/planning/trajectory").split(",")

from .stops import yaw_to_q

ROUTE_SET_TIMEOUT_SEC = 8.0
ENGAGE_RETRIES = 5
ENGAGE_RETRY_SEC = 2.0
AUTO_READY_WAIT_SEC = 10.0   # 전환 요청 전에 is_autonomous_mode_available 을 기다리는 최대 시간
STATIONARY_WAIT_SEC = 5.0
STATIONARY_SPEED = 0.05
RS_NAME = {RouteState.UNSET: "UNSET", RouteState.SET: "SET", RouteState.ARRIVED: "ARRIVED",
           RouteState.CHANGING: "CHANGING"}
OBJ_LABEL = {0: "unknown", 1: "car", 2: "truck", 3: "bus", 4: "trailer", 5: "motorcycle", 6: "bicycle",
             7: "pedestrian"}


def parse_supervisor_text(txt):
    """'ON 단계=BRAKE 속도=3.2km/h 제한=4.0km/h 객체=2(가상 0) 경로=있음 사유=BRAKE:ab12 ttc=2.1s ...'
    -> {"state": "BRAKE", "reason": "...", "enabled": True}. 감시 OFF 면 None (차를 세우지 않으므로)"""
    txt = txt.strip()
    if not txt.startswith(("ON", "OFF")) or "단계=" not in txt:
        return None
    if txt.startswith("OFF"):
        return None
    tier = txt.split("단계=", 1)[1].split()[0].upper()
    reason = txt.split("사유=", 1)[1].strip() if "사유=" in txt else ""
    return {"state": tier, "reason": reason, "enabled": True, "src": "safety_supervisor/status"}


class RosBackend:
    def __init__(self, node, objects_topic=None):
        self.node = node
        self.log = lambda level, text: None
        n = node
        self.cli_set = n.create_client(SetRoutePoints, '/api/routing/set_route_points')
        self.cli_change = n.create_client(SetRoutePoints, '/api/routing/change_route_points')
        self.cli_clear = n.create_client(ClearRoute, '/api/routing/clear_route')
        self.cli_auto = n.create_client(ChangeOperationMode, '/api/operation_mode/change_to_autonomous')
        self.cli_stop = n.create_client(ChangeOperationMode, '/api/operation_mode/change_to_stop')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        n.create_subscription(RouteState, '/api/routing/state', self._rs_cb, latched)
        n.create_subscription(OperationModeState, '/api/operation_mode/state', self._op_cb, latched)
        n.create_subscription(Odometry, '/localization/kinematic_state', self._odom_cb, 10)
        topic = objects_topic or os.environ.get("SHUTTLE_OBJECTS_TOPIC", "/perception/object_recognition/objects")
        if PredictedObjects is not None:
            n.create_subscription(PredictedObjects, topic, self._obj_cb, 10)
            self.objects_ok = True
        else:
            self.objects_ok = False
        self._rs = None
        self._op = None
        self._auto_ok = None
        self._pose = None
        self._speed = 0.0
        self._odo = 0.0
        self._last_odom_t = None
        self._objs = []
        self._objs_t = 0.0
        self._lock = threading.Lock()

        # 제어(성주) 연결
        self.safety_topic = os.environ.get("SHUTTLE_SAFETY_TOPIC", "/shuttle/safety/state")
        self.hold_via = os.environ.get("SHUTTLE_HOLD_VIA", "auto")
        self._ctl = None
        self._ctl_t = 0.0
        self._ctl_from_text = False
        self._factors = []
        self._factors_t = 0.0
        self._hold_mode = None           # 지금 걸린 유턴 대기를 어떤 방법으로 걸었는지
        n.create_subscription(String, self.safety_topic, self._ctl_cb, 10)
        self.pub_hold = n.create_publisher(String, '/shuttle/judgement/hold', latched)
        self.pub_hold.publish(String(data=json.dumps({"hold": False, "reason": ""})))
        if VelocityFactorArray is not None:
            n.create_subscription(VelocityFactorArray, '/api/planning/velocity_factors', self._vf_cb, 10)
        # 성주 v2 원본 safety_supervisor 의 글자 상태 ("ON 단계=BRAKE ... 사유=...") 도 읽음 (통합판을 안 띄웠을 때)
        n.create_subscription(String, '/safety_supervisor/status', self._sv_text_cb, 10)
        # 경로 계획이 살아 있는지 (trajectory 가 오는지)
        self._traj_t = None
        if Trajectory is not None:
            be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            for t in TRAJ_TOPICS:
                n.create_subscription(Trajectory, t.strip(), self._traj_cb, be)

    # ---------- 콜백 ----------
    def _rs_cb(self, msg):
        self._rs = msg.state

    def _op_cb(self, msg):
        self._op = msg.mode
        self._auto_ok = getattr(msg, "is_autonomous_mode_available", None)   # Autoware 가 지금 자율주행 전환을 받아 줄 수 있는지

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self._pose = (p.x, p.y, yaw)
        self._speed = abs(msg.twist.twist.linear.x)
        now = time.time()
        if self._last_odom_t is not None:
            self._odo += self._speed * min(now - self._last_odom_t, 0.5)
        self._last_odom_t = now

    def _obj_cb(self, msg):
        out = []
        for o in msg.objects:
            k = o.kinematics
            pose = k.initial_pose_with_covariance.pose
            p, q = pose.position, pose.orientation
            v = k.initial_twist_with_covariance.twist.linear       # 물체 좌표계 속도 -> 지도 좌표계로 돌림
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            vx = v.x * math.cos(yaw) - v.y * math.sin(yaw)
            vy = v.x * math.sin(yaw) + v.y * math.cos(yaw)
            label = max(o.classification, key=lambda c: c.probability).label if o.classification else 0
            oid = bytes(o.object_id.uuid).hex() if hasattr(o, "object_id") else None
            out.append({"id": oid, "x": p.x, "y": p.y, "vx": vx, "vy": vy, "speed": math.hypot(vx, vy),
                        "cls": OBJ_LABEL.get(label, "unknown")})
        with self._lock:
            self._objs, self._objs_t = out, time.time()

    def _ctl_cb(self, msg):
        txt = msg.data.strip()
        try:
            d = json.loads(txt)
            if not isinstance(d, dict):
                d = {"state": str(d)}
        except ValueError:
            d = {"state": txt}
        d["state"] = str(d.get("state", "")).upper()
        self._ctl, self._ctl_t, self._ctl_from_text = d, time.time(), False

    def _sv_text_cb(self, msg):
        """성주 v2 원본 상태 글자. JSON 상태(/shuttle/safety/state)가 오고 있으면 그쪽이 우선"""
        if time.time() - self._ctl_t < 1.0 and not self._ctl_from_text:
            return
        d = parse_supervisor_text(msg.data)
        if d is not None:
            self._ctl, self._ctl_t, self._ctl_from_text = d, time.time(), True

    def _traj_cb(self, msg):
        self._traj_t = time.time()

    def planner_age(self):
        """자율주행 중 마지막 경로 계획 출력에서 지난 초. 한 번도 못 받았으면 None (토픽 이름이 다를 수 있어 경고 안 함)"""
        if self._traj_t is None or not self.is_autonomous():
            return None
        return time.time() - self._traj_t

    def _vf_cb(self, msg):
        out = []
        for f in msg.factors:
            if f.status == VelocityFactor.STOPPED or (f.distance < 3.0 and self._speed < 0.2):
                out.append(f.behavior or "unknown")
        self._factors, self._factors_t = out, time.time()

    def control_state(self):
        """제어 상태 (2초 넘게 안 오면 None = 제어 노드 없음)"""
        return self._ctl if time.time() - self._ctl_t < 2.0 else None

    def stop_factors(self):
        return list(self._factors) if time.time() - self._factors_t < 2.0 else []

    def control_alive(self):
        return self.control_state() is not None and self.pub_hold.get_subscription_count() > 0

    # ---------- 상태 ----------
    def route_state(self):
        return RS_NAME.get(self._rs) if self._rs is not None else None

    def is_autonomous(self):
        return self._op == OperationModeState.AUTONOMOUS

    def speed(self):
        return self._speed

    def pose(self):
        return self._pose

    def odometer(self):
        return self._odo

    def objects(self):
        with self._lock:
            if time.time() - self._objs_t > 1.0:     # 오래된 인지 결과는 버림
                return []
            return list(self._objs)

    # ---------- 서비스 ----------
    def call(self, client, req, label, timeout=10.0):
        if not client.wait_for_service(timeout_sec=3.0):
            self.log("error", f'{label} 서비스를 찾을 수 없습니다.')
            return None
        future = client.call_async(req)
        t0 = time.time()
        while not future.done() and time.time() - t0 < timeout:
            time.sleep(0.05)
        if not future.done():
            self.log("error", f'{label} 응답 없음')
            return None
        res = future.result()
        if not res.status.success:
            self.log("warn", f'{label} 실패: {res.status.message}')
        return res

    def _route_req(self, goal, vias):
        req = SetRoutePoints.Request()
        req.header.frame_id = 'map'
        req.header.stamp = self.node.get_clock().now().to_msg()
        g = Pose()
        g.position.x, g.position.y, g.position.z = goal[0], goal[1], 0.0
        g.orientation.z, g.orientation.w = goal[2], goal[3]
        req.goal = g
        for x, y, yaw in vias:
            p = Pose()
            p.position.x, p.position.y = x, y
            p.orientation.z, p.orientation.w = yaw_to_q(yaw)
            req.waypoints.append(p)
        return req

    def _wait_route(self, states, timeout=ROUTE_SET_TIMEOUT_SEC):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self._rs in states:
                return True
            time.sleep(0.1)
        return False

    def depart(self, goal, vias, aborted):
        """정지 모드 -> 경로 지우기 -> 경유점 포함 경로 설정 -> 자율주행"""
        if self._rs != RouteState.UNSET:
            if self._op == OperationModeState.AUTONOMOUS:
                self.call(self.cli_stop, ChangeOperationMode.Request(), '정지 모드 전환')
                time.sleep(0.5)
            known = self._rs is not None
            res = self.call(self.cli_clear, ClearRoute.Request(), '경로 지우기')
            if (res is None or not res.status.success) and known:
                return False, '경로 지우기 실패'
            self._wait_route((RouteState.UNSET,), 3.0)
        if aborted():
            return False, '비상정지로 중단'
        res = self.call(self.cli_set, self._route_req(goal, vias), '경로 설정')
        if res is None or not res.status.success:
            return False, '경로가 설정되지 않음 (초기 위치가 차선 위인지 확인)'
        if not self._wait_route((RouteState.SET,)):
            return False, '경로 상태가 SET 이 되지 않음'
        if not self.engage(aborted):
            return False, '자율주행 전환 실패'
        return True, ''

    def change_route(self, goal, vias):
        res = self.call(self.cli_change, self._route_req(goal, vias), '경로 변경')
        if res is None or not res.status.success:
            return False, (res.status.message if res is not None else '응답 없음')
        self._wait_route((RouteState.SET,))
        return True, ''

    def engage(self, aborted):
        if aborted():
            return False
        if self._op == OperationModeState.AUTONOMOUS:
            return True
        for attempt in range(1, ENGAGE_RETRIES + 1):
            t0 = time.time()       # Autoware 는 차가 완전히 서 있어야 전환을 받아 준다
            while self._speed > STATIONARY_SPEED and time.time() - t0 < STATIONARY_WAIT_SEC:
                time.sleep(0.1)
            # 경로를 건 직전에는 궤적이 아직 안 나와 '전환 불가'일 수 있음 (긴 구간·경유점 구간일수록 늦음, 12/15 양성재 -> 후문)
            # -> Autoware 가 전환 가능하다고 알릴 때까지 기다린 뒤 요청
            t1 = time.time()
            while self._auto_ok is False and time.time() - t1 < AUTO_READY_WAIT_SEC and not aborted():
                time.sleep(0.2)
            if self._auto_ok is False:
                self.log("warn", f'Autoware 가 아직 자율주행 전환 불가 상태입니다 ({AUTO_READY_WAIT_SEC:.0f}초 기다림). '
                                 '궤적이 안 나오거나, 차가 경로에서 벗어나 있거나, 비상정지가 걸려 있을 수 있습니다.')
                if self._traj_t is None or time.time() - self._traj_t > 5.0:
                    # 규민 handoff_planning 10절: 새 경로를 받는 순간 behavior_planning_container 가 죽는 일이 있음(exit -6 RCLError)
                    self.log("error", '경로 계획 출력(궤적)이 5초 넘게 없습니다. 새 경로를 받다가 Autoware 계획 컨테이너가 '
                                      '죽었을 수 있습니다(규민 기록: behavior_planning_container). CARLA 는 두고 Autoware 만 '
                                      '다시 띄운 뒤 재시도하세요.')
            if aborted():
                return False
            res = self.call(self.cli_auto, ChangeOperationMode.Request(),
                            f'자율주행 전환 ({attempt}/{ENGAGE_RETRIES})', timeout=5.0)
            if res is not None and res.status.success:
                return True
            if attempt < ENGAGE_RETRIES:
                time.sleep(ENGAGE_RETRY_SEC)
        return False

    def stop(self):
        res = self.call(self.cli_stop, ChangeOperationMode.Request(), '정지 모드 전환', timeout=3.0)
        return res is not None and res.status.success

    def set_hold(self, on, reason="uturn"):
        if on:
            mode = self.hold_via if self.hold_via in ("control", "stop") else (
                "control" if self.control_alive() else "stop")
            self._hold_mode = mode
            if mode == "control":
                self.pub_hold.publish(String(data=json.dumps({"hold": True, "reason": reason})))
                self.log("info", '제어에 정지 유지를 요청했습니다 (속도 0).')
                return True
            return self.stop()
        mode, self._hold_mode = self._hold_mode, None
        self.pub_hold.publish(String(data=json.dumps({"hold": False, "reason": ""})))
        if mode == "control":
            return True
        return self.engage(lambda: False)
