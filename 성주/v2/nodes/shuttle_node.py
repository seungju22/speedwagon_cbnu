#!/usr/bin/env python3
"""캠퍼스 셔틀 제어 노드 (v0.7)

Autoware AD API만 사용하므로 planning_simulator / AWSIM 어디서든 동일하게 동작한다.

명령은 /shuttle/command (std_msgs/String) 로 받는다.
  call <픽업지> <목적지>        예) call library front_gate
  boarded                       승객 탑승 완료 -> 목적지로 출발
  pause / resume                일시정지 / 재개
  estop / estop_clear           비상정지 / 비상정지 해제
  speed <km/h>                  속도 제한을 직접 지정 (0~30). 이후 자동 속도 정책은 꺼진다
  speed auto                    자동 속도 정책으로 복귀
  cancel                        현재 임무와 대기열 전부 취소 후 정지
  cancel_call <픽업지> <목적지>  대기열의 특정 호출만 취소
  queue                         대기열 출력
  home on / home off            호출이 없을 때 대기 지점으로 자동 복귀 켜기/끄기
  status                        현재 상태 로그 출력
  help                          명령어 목록 출력

정차 장소 이름: library, front_gate, back_gate

[서비스 운영]
- 탑승 대기가 BOARDING_TIMEOUT_SEC 를 넘으면 임무를 취소한다.
- 호출이 없는 상태가 IDLE_RETURN_SEC 이상 지속되면 HOME_STOP 으로 복귀한다.
  (복귀 중 새 호출이 오면 복귀를 중단하고 바로 임무를 시작한다)

[장애물 연동 대응]
- 자율주행 중인데 STALL_SEC 이상 서 있으면 경고 로그를 남기고, 다시 움직이면 재개 로그를 남긴다.
- STALL_RETRY_SEC 이상 계속 서 있으면 경로를 다시 설정한다 (최대 MAX_RETRIES 회).
  그래도 해결되지 않으면 임무를 중단하고 차량을 정지 모드로 돌린다.

[구간별 속도 정책] (km/h, 상단 상수에서 조정)
- 기본 CRUISE_KMH, 승객이 타고 있는 구간은 PASSENGER_KMH 이하, 구간별 상한은 ROUTE_SPEED_KMH.
- 목표 정차 지점 APPROACH_M 안으로 들어오면 APPROACH_KMH 로 감속한다.
"""
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger

from autoware_internal_planning_msgs.msg import VelocityLimit
from autoware_adapi_v1_msgs.msg import RouteState, OperationModeState
from autoware_adapi_v1_msgs.srv import SetRoutePoints, ClearRoute, ChangeOperationMode
from tier4_control_msgs.srv import SetPause

# 충북대 캠퍼스 순환 노선 지도(v3.3d)의 정류장 3곳 (map 프레임, 단위 m, yaw는 라디안).
# 출처: 규민 폴더 circulation_v33d_r1.yaml 의 goal 값. yaw = 2*atan2(qz, qw).
# 순환 방향: 정문 안쪽 -> 후문 안쪽 -> 도서관 북문 -> 정문 안쪽 (일방향 고리라 역방향 호출은 한 바퀴 돌아서 감)
STOPS = {
    "library":    {"x": 572.721, "y": 566.217, "yaw": 2.6688},    # 도서관 남문(건너편) (lib_south_nw)
    "front_gate": {"x": 379.257, "y": 886.011, "yaw": 2.5165},    # 정문 안쪽 (main_gate_inner_nw)
    "back_gate":  {"x": 959.052, "y": 289.852, "yaw": -0.6480},   # 후문 안쪽 (back_gate_inner_se)
}

# 호출받은 픽업지에 이미 이 거리(m) 안에 있으면 이동 없이 바로 탑승 대기로 넘어간다
NEAR_STOP_M = 5.0

# ---- 서비스 운영 ----
BOARDING_TIMEOUT_SEC = 180.0   # 탑승 대기 제한 (손으로 시험할 때는 넉넉하게)
IDLE_RETURN_SEC = 30.0         # 호출이 없을 때 이 시간 뒤 대기 지점으로 복귀
HOME_STOP = "library"          # 대기 지점
HOME_BLOCK_SEC = 120.0         # 취소, 중단, 복귀 실패 뒤 자동 복귀를 쉬는 시간

# ---- 장애물 연동 대응 ----
STALL_SEC = 8.0                # 이 시간 이상 서 있으면 경고
STALL_REPEAT_SEC = 15.0        # 경고 반복 간격
STALL_RETRY_SEC = 30.0         # 이 시간 이상 서 있으면 경로 재설정 (또는 중단)
MAX_RETRIES = 2                # 경로 재설정 최대 횟수

# ---- 구간별 속도 정책 (km/h) ----
SPEED_LIMIT_MAX_KMH = 30.0
CRUISE_KMH = 15.0              # 빈 차로 이동할 때 (Autoware 기본 최대 속도와 같은 값)
PASSENGER_KMH = 10.0           # 승객이 타고 있을 때 상한
APPROACH_M = 30.0              # 목표 지점까지 이 거리 안이면 감속
APPROACH_KMH = 8.0
# 승객이 타고 있는 구간(픽업지, 목적지)별 상한. 없는 구간은 CRUISE_KMH 로 본다.
ROUTE_SPEED_KMH = {
    ("library", "front_gate"): 15.0,
    ("front_gate", "back_gate"): 15.0,
    ("back_gate", "library"): 15.0,
}

IDLE, TO_PICKUP, WAIT_BOARDING, TO_DEST, RETURN_HOME = (
    "IDLE", "TO_PICKUP", "WAIT_BOARDING", "TO_DEST", "RETURN_HOME")
MOVING_STATES = (TO_PICKUP, TO_DEST, RETURN_HOME)

HELP_TEXT = (
    "명령어: call <픽업지> <목적지> | boarded | pause | resume | estop | estop_clear | "
    "speed <km/h> | speed auto | cancel | cancel_call <픽업지> <목적지> | queue | "
    "home on/off | status | help")


def make_pose(x, y, yaw):
    p = Pose()
    p.position.x, p.position.y = float(x), float(y)
    p.orientation.z = math.sin(yaw / 2.0)
    p.orientation.w = math.cos(yaw / 2.0)
    return p


class ShuttleNode(Node):
    def __init__(self):
        super().__init__("shuttle_node")

        # AD API 상태 토픽은 transient_local 이므로 QoS를 맞춘다
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(RouteState, "/api/routing/state", self.on_route, qos)
        self.create_subscription(OperationModeState, "/api/operation_mode/state", self.on_mode, qos)
        self.create_subscription(String, "/shuttle/command", self.on_command, 10)
        qos_be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                            history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Odometry, "/localization/kinematic_state", self.on_odom, qos_be)
        self.pose_xy = None
        self.speed = None

        # 속도 제한 토픽의 구독자가 transient_local 이므로 발행자도 맞춘다
        qos_latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST)
        self.pub_limit = self.create_publisher(
            VelocityLimit, "/planning/scenario_planning/max_velocity", qos_latched)
        self.cli_estop = self.create_client(
            Trigger, "/control/vehicle_cmd_gate/external_emergency_stop")
        self.cli_estop_clear = self.create_client(
            Trigger, "/control/vehicle_cmd_gate/clear_external_emergency_stop")

        self.cli_route = self.create_client(SetRoutePoints, "/api/routing/set_route_points")
        self.cli_clear = self.create_client(ClearRoute, "/api/routing/clear_route")
        self.cli_auto = self.create_client(ChangeOperationMode, "/api/operation_mode/change_to_autonomous")
        self.cli_stop = self.create_client(ChangeOperationMode, "/api/operation_mode/change_to_stop")
        self.cli_pause = self.create_client(SetPause, "/control/vehicle_cmd_gate/set_pause")

        self.state = IDLE
        self.queue = deque()          # (pickup, dest)
        self.job = None               # 현재 임무 (pickup, dest)
        self.target_stop = None       # 지금 향하고 있는 정차 장소 이름
        self.pending_stop = None
        self.route_state = RouteState.UNKNOWN
        self.mode = OperationModeState.UNKNOWN
        self.route_seen_set = False   # 새 경로가 SET 이 된 것을 본 뒤에만 도착 판정
        self.auto_requested = False
        self.paused = False
        self.estopped = False
        self.last_auto_try = 0.0

        # 서비스 운영
        self.idle_since = None
        self.wait_since = None
        self.home_enabled = True
        self.home_block_until = 0.0

        # 정지 감시와 재시도
        self.stall_since = None
        self.stall_reported = False
        self.stall_last_log = 0.0
        self.retries = 0

        # 속도 정책
        self.manual_speed = None      # None 이면 자동 정책
        self.speed_limit_kmh = None   # 마지막으로 발행한 값
        self.last_pub_time = 0.0

        self.create_timer(0.2, self.tick)
        self.get_logger().info("셔틀 노드 시작. /shuttle/command 로 명령을 보내세요. ('help' 로 목록 확인)")

    # ---------- 입력 ----------
    def on_route(self, msg):
        self.route_state = msg.state
        if msg.state == RouteState.SET:
            self.route_seen_set = True

    def on_mode(self, msg):
        self.mode = msg.mode

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose_xy = (p.x, p.y)
        self.speed = msg.twist.twist.linear.x

    def dist_to_stop(self, stop_name):
        if self.pose_xy is None:
            return None
        s = STOPS[stop_name]
        return math.hypot(self.pose_xy[0] - s["x"], self.pose_xy[1] - s["y"])

    def near_stop(self, stop_name):
        d = self.dist_to_stop(stop_name)
        return d is not None and d < NEAR_STOP_M

    def on_command(self, msg):
        args = msg.data.strip().split()
        if not args:
            return
        cmd = args[0].lower()
        if cmd == "call" and len(args) == 3:
            pickup, dest = args[1], args[2]
            if pickup not in STOPS or dest not in STOPS or pickup == dest:
                self.get_logger().warn(f"잘못된 호출: {pickup} -> {dest} (가능: {list(STOPS)})")
                return
            self.queue.append((pickup, dest))
            self.get_logger().info(f"호출 접수: {pickup} -> {dest} (대기열 {len(self.queue)})")
        elif cmd == "boarded":
            if self.state == WAIT_BOARDING:
                self.get_logger().info("탑승 완료, 목적지로 출발")
                self.start_leg(TO_DEST, self.job[1])
            else:
                self.get_logger().warn("지금은 탑승 대기 상태가 아닙니다")
        elif cmd == "pause":
            self.set_pause(True)
        elif cmd == "resume":
            self.set_pause(False)
        elif cmd == "estop":
            self.call(self.cli_estop, Trigger.Request(), self.on_estop_done)
        elif cmd == "estop_clear":
            self.call(self.cli_estop_clear, Trigger.Request(), self.on_estop_clear_done)
        elif cmd == "speed" and len(args) == 2:
            if args[1].lower() == "auto":
                self.manual_speed = None
                self.get_logger().info("속도 정책: 자동 모드로 복귀")
                return
            try:
                kmh = float(args[1])
            except ValueError:
                self.get_logger().warn(f"속도 값이 숫자가 아닙니다: {args[1]}")
                return
            if not 0.0 <= kmh <= SPEED_LIMIT_MAX_KMH:
                self.get_logger().warn(f"속도는 0~{SPEED_LIMIT_MAX_KMH:.0f} km/h 범위로 입력하세요")
                return
            self.manual_speed = kmh
            self.apply_speed(kmh, force=True)
            self.get_logger().info("직접 지정 모드입니다. 자동 정책으로 돌아가려면 'speed auto'")
        elif cmd == "cancel":
            self.cancel_job()
        elif cmd == "cancel_call" and len(args) == 3:
            key = (args[1], args[2])
            if key in self.queue:
                self.queue.remove(key)
                self.get_logger().info(f"대기열에서 호출 취소: {args[1]} -> {args[2]} (남은 대기열 {len(self.queue)})")
            else:
                self.get_logger().warn(f"대기열에 없는 호출입니다: {args[1]} -> {args[2]}")
        elif cmd == "queue":
            self.get_logger().info(f"현재 임무={self.job} 대기열={list(self.queue)}")
        elif cmd == "home" and len(args) == 2 and args[1].lower() in ("on", "off"):
            self.home_enabled = args[1].lower() == "on"
            self.idle_since = None
            self.get_logger().info(f"대기 지점 자동 복귀: {'켜짐' if self.home_enabled else '꺼짐'}")
        elif cmd == "help":
            self.get_logger().info(HELP_TEXT)
        elif cmd == "status":
            spd = "알 수 없음" if self.speed is None else f"{self.speed * 3.6:.1f} km/h"
            mode_s = "자동" if self.manual_speed is None else f"직접 {self.manual_speed:.1f}"
            self.get_logger().info(
                f"state={self.state} job={self.job} target={self.target_stop} "
                f"queue={list(self.queue)} route={self.route_state} mode={self.mode} "
                f"paused={self.paused} estop={self.estopped} 현재속도={spd} "
                f"속도제한={self.speed_limit_kmh} (정책: {mode_s}) 재시도={self.retries}/{MAX_RETRIES} "
                f"자동복귀={self.home_enabled}")
        else:
            self.get_logger().warn(f"알 수 없는 명령: {msg.data} ('help' 로 목록 확인)")

    # ---------- 상태머신 ----------
    def tick(self):
        now = time.monotonic()
        self.check_stall(now)
        self.update_speed_policy()
        if self.state != IDLE:
            self.idle_since = None
        if self.state != WAIT_BOARDING:
            self.wait_since = None

        if self.state == IDLE:
            self.tick_idle(now)
            return

        if self.state == WAIT_BOARDING:
            self.tick_waiting(now)
            return

        # 이하 TO_PICKUP / TO_DEST / RETURN_HOME
        if self.state == RETURN_HOME and self.queue:
            self.get_logger().info("복귀 중 호출이 접수되어 복귀를 중단하고 임무를 시작합니다")
            self.state = IDLE
            self.target_stop = None
            self.tick_idle(now)
            return

        # 경로가 SET 이 되고, 운행 모드가 STOP 이면 자율주행 전환
        # 도착 직후에는 Autoware 가 스스로 STOP 으로 바꾸므로, 경로가 SET 상태일 때만 요청한다
        if (self.route_seen_set and self.route_state == RouteState.SET
                and self.mode == OperationModeState.STOP
                and not self.auto_requested
                and now - self.last_auto_try > 1.0):
            self.auto_requested = True
            self.last_auto_try = now
            self.call(self.cli_auto, ChangeOperationMode.Request(), self.on_auto_done)

        # 도착 판정
        if self.route_seen_set and self.route_state == RouteState.ARRIVED:
            if self.state == TO_PICKUP:
                self.get_logger().info(f"픽업지({self.job[0]}) 도착. 'boarded' 명령을 기다립니다.")
                self.state = WAIT_BOARDING
                self.target_stop = None
            elif self.state == TO_DEST:
                self.get_logger().info(f"목적지({self.job[1]}) 도착. 임무 완료.")
                self.job = None
                self.state = IDLE
                self.target_stop = None
            else:
                self.get_logger().info(f"대기 지점({HOME_STOP}) 복귀 완료.")
                self.state = IDLE
                self.target_stop = None

    def tick_idle(self, now):
        if self.queue:
            self.idle_since = None
            self.job = self.queue.popleft()
            self.get_logger().info(f"임무 시작: {self.job[0]} -> {self.job[1]}")
            self.start_leg(TO_PICKUP, self.job[0])
            return
        # 호출이 없을 때 대기 지점으로 복귀
        if (not self.home_enabled or self.paused or self.estopped
                or self.pose_xy is None or now < self.home_block_until
                or self.near_stop(HOME_STOP)):
            self.idle_since = None
            return
        if self.idle_since is None:
            self.idle_since = now
            return
        if now - self.idle_since > IDLE_RETURN_SEC:
            self.idle_since = None
            self.get_logger().info(
                f"호출이 {IDLE_RETURN_SEC:.0f}초 이상 없어 대기 지점({HOME_STOP})으로 복귀합니다")
            self.start_leg(RETURN_HOME, HOME_STOP)

    def tick_waiting(self, now):
        if self.wait_since is None:
            self.wait_since = now
            return
        if now - self.wait_since > BOARDING_TIMEOUT_SEC:
            self.get_logger().warn(
                f"탑승 대기 {BOARDING_TIMEOUT_SEC:.0f}초 초과: 임무를 취소합니다 ({self.job})")
            self.job = None
            self.state = IDLE
            self.wait_since = None

    def start_leg(self, new_state, stop_name, retry=False):
        if new_state == TO_PICKUP and not retry and self.near_stop(stop_name):
            # 이미 픽업지에 있으면 같은 위치로 경로를 만들 수 없으므로 이동 없이 탑승 대기로 전환
            self.get_logger().info(
                f"이미 {stop_name} 에 있습니다. 이동 없이 탑승 대기로 전환 ('boarded' 를 기다립니다)")
            self.state = WAIT_BOARDING
            self.target_stop = None
            return
        self.state = new_state
        self.target_stop = stop_name
        self.pending_stop = stop_name
        if not retry:
            self.retries = 0
        self.route_seen_set = False
        self.auto_requested = False
        self.stall_since = None
        self.stall_reported = False
        # 이전 경로가 남아 있으면 set_route_points 가 'The route is already set.' 으로
        # 실패하므로, 먼저 기존 경로를 지운 뒤 새 경로를 설정한다.
        self.get_logger().info(f"기존 경로 정리 후 경로 설정 -> {stop_name}")
        self.call(self.cli_clear, ClearRoute.Request(), self.on_clear_done)

    def on_clear_done(self, fut):
        # 지우기가 실패해도(이미 비어 있는 경우 등) 무시하고 경로 설정을 시도한다
        res = fut.result()
        if res is not None and not res.status.success:
            self.get_logger().info(f"경로 지우기 응답: {res.status.message} (무시하고 진행)")
        s = STOPS[self.pending_stop]
        req = SetRoutePoints.Request()
        req.header.frame_id = "map"
        req.header.stamp = self.get_clock().now().to_msg()
        req.option.allow_goal_modification = False
        req.goal = make_pose(s["x"], s["y"], s["yaw"])
        self.get_logger().info(f"경로 설정 요청 -> {self.pending_stop}")
        self.call(self.cli_route, req, self.on_route_done)

    def cancel_job(self):
        self.get_logger().warn("임무 취소")
        self.queue.clear()
        self.job = None
        self.state = IDLE
        self.target_stop = None
        self.home_block_until = time.monotonic() + HOME_BLOCK_SEC
        self.call(self.cli_clear, ClearRoute.Request(), None)
        self.call(self.cli_stop, ChangeOperationMode.Request(), None)

    def abort_job(self, reason):
        """이상 상황으로 현재 임무를 중단한다. 대기열은 유지한다."""
        self.get_logger().error(f"임무 중단: {reason} (임무 {self.job}). 차량을 정지 모드로 돌립니다.")
        self.job = None
        self.state = IDLE
        self.target_stop = None
        self.stall_since = None
        self.stall_reported = False
        self.home_block_until = time.monotonic() + HOME_BLOCK_SEC
        self.call(self.cli_clear, ClearRoute.Request(), None)
        self.call(self.cli_stop, ChangeOperationMode.Request(), None)

    def set_pause(self, value):
        req = SetPause.Request()
        req.pause = value
        self.paused = value
        self.get_logger().info("일시정지" if value else "재개")
        self.call(self.cli_pause, req, None)

    # ---------- 속도 정책 ----------
    def desired_speed_kmh(self):
        if self.manual_speed is not None:
            return self.manual_speed
        kmh = CRUISE_KMH
        if self.state == TO_DEST and self.job:
            kmh = min(ROUTE_SPEED_KMH.get((self.job[0], self.job[1]), CRUISE_KMH), PASSENGER_KMH)
        if self.state in MOVING_STATES and self.target_stop:
            d = self.dist_to_stop(self.target_stop)
            if d is not None and d < APPROACH_M:
                kmh = min(kmh, APPROACH_KMH)
        return kmh

    def update_speed_policy(self):
        self.apply_speed(self.desired_speed_kmh())

    def apply_speed(self, kmh, force=False):
        """속도 제한을 발행한다. 값이 바뀌었거나 5초가 지났을 때만 다시 발행한다."""
        now = time.monotonic()
        changed = self.speed_limit_kmh is None or abs(kmh - self.speed_limit_kmh) >= 0.05
        if not force and not changed and now - self.last_pub_time < 5.0:
            return
        msg = VelocityLimit()
        msg.stamp = self.get_clock().now().to_msg()
        msg.max_velocity = float(kmh) / 3.6
        msg.use_constraints = False
        msg.sender = "shuttle_node"
        self.pub_limit.publish(msg)
        self.last_pub_time = now
        self.speed_limit_kmh = kmh
        if changed or force:
            self.get_logger().info(f"속도 제한 설정: {kmh:.1f} km/h ({msg.max_velocity:.2f} m/s)")

    # ---------- 비상정지 ----------
    def on_estop_done(self, fut):
        res = fut.result()
        if res is not None and res.success:
            self.estopped = True
            self.get_logger().warn("비상정지 작동. 해제하려면 'estop_clear' 를 보내세요.")
        else:
            msg = res.message if res else "응답 없음"
            self.get_logger().error(f"비상정지 요청 실패: {msg}")

    def on_estop_clear_done(self, fut):
        res = fut.result()
        if res is not None and res.success:
            self.estopped = False
            self.get_logger().info("비상정지 해제")
        else:
            msg = res.message if res else "응답 없음"
            self.get_logger().error(f"비상정지 해제 실패: {msg}")

    # ---------- 정지 감시 ----------
    def check_stall(self, now):
        """자율주행 중인데 서 있는 상태(장애물, 보행로 정지 등)를 감지한다.
        오래 계속되면 경로를 다시 설정하고, 그래도 안 되면 임무를 중단한다."""
        if self.speed is None or self.state not in MOVING_STATES:
            self.stall_since = None
            self.stall_reported = False
            return
        driving_expected = (self.mode == OperationModeState.AUTONOMOUS
                            and self.route_state == RouteState.SET
                            and not self.paused and not self.estopped)
        moving = abs(self.speed) > 0.05
        if moving or not driving_expected:
            if self.stall_reported and moving:
                self.get_logger().info("정지 해제: 주행을 재개했습니다.")
            self.stall_since = None
            self.stall_reported = False
            return
        if self.stall_since is None:
            self.stall_since = now
            return
        stalled = now - self.stall_since
        if stalled > STALL_SEC and (not self.stall_reported
                                    or now - self.stall_last_log > STALL_REPEAT_SEC):
            self.stall_reported = True
            self.stall_last_log = now
            self.get_logger().warn(
                f"주행 중이어야 하는데 {stalled:.0f}초째 정지 중 "
                "(장애물, 보행로 정지, 속도 제한 등을 확인하세요)")
        if stalled > STALL_RETRY_SEC:
            if self.retries < MAX_RETRIES:
                self.retries += 1
                self.get_logger().warn(
                    f"{stalled:.0f}초째 정지: 경로를 다시 설정합니다 (재시도 {self.retries}/{MAX_RETRIES})")
                self.start_leg(self.state, self.target_stop, retry=True)
            else:
                self.abort_job(f"{stalled:.0f}초째 정지, 경로 재설정 {MAX_RETRIES}회로 해결되지 않음")

    # ---------- 서비스 호출 헬퍼 ----------
    def call(self, client, req, done_cb):
        if not client.service_is_ready():
            self.get_logger().error(f"서비스 준비 안 됨: {client.srv_name}")
            return
        fut = client.call_async(req)
        if done_cb:
            fut.add_done_callback(done_cb)

    def on_route_done(self, fut):
        res = fut.result()
        if res is None or not res.status.success:
            msg = res.status.message if res else "응답 없음"
            self.get_logger().error(f"경로 설정 실패: {msg} -> 임무 중단")
            if "empty" in msg:
                self.get_logger().error(
                    "힌트: 현재 차량 위치에서 목표까지 이어지는 경로가 없습니다 "
                    "(일방통행으로 되돌아갈 수 없거나, 목표가 차로 위가 아닐 수 있음)")
            if self.state == RETURN_HOME:
                self.home_block_until = time.monotonic() + HOME_BLOCK_SEC
            self.job = None
            self.state = IDLE
            self.target_stop = None

    def on_auto_done(self, fut):
        res = fut.result()
        if res is None or not res.status.success:
            msg = res.status.message if res else "응답 없음"
            if "in progress" in msg:
                self.get_logger().info("모드 전환이 이미 진행 중입니다 (정상, 잠시 후 상태 확인)")
            else:
                self.get_logger().warn(f"자율주행 전환 실패: {msg} (재시도)")
            self.auto_requested = False
        else:
            self.get_logger().info("자율주행 시작")


def main():
    rclpy.init()
    node = ShuttleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
