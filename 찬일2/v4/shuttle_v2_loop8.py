#!/usr/bin/env python3
"""셔틀 v2 loop8: loop7 + 정류장 6개 + 버튼 GUI + 비상정지 + 버튼 취소 + 대기 장소

loop7 에서 달라진 점
- 정류장 6개 (개성재 추가). 좌표·구간 거리는 규민/handoff3/map/data/routes/circulation_v33d_r1.yaml 기준
    1 정문 -> 2 양성재 -> 3 후문 -> 4 도서관남문 -> 5 도서관북문 -> 6 개성재 -> 1 ...
- 버튼 GUI (tkinter). 정류장 호출 / 차 안 도착지 / 하차벨 / 문 열림(누르고 있으면 계속 열림) / 문 닫힘 /
  비상정지 / 비상정지 해제 / 재시도. GUI 를 못 띄우면 터미널 입력만으로도 전부 된다.
- 비상정지: 어느 상태에서든 즉시 정지 모드(change_to_stop). 출발 준비 중이던 작업도 끊는다.
  해제는 차가 완전히 서 있고 문이 닫혀 있을 때만. 해제하면 하던 일을 이어서 한다.
- 하차벨은 정류장 버튼과 별개: 켜면 가장 가까운 다음 정류장에 무조건 서고, 다시 누르면 취소
- 정류장 호출은 엘리베이터처럼 ▲▼ 방향 버튼. 지금은 ▲(순환 방향)만 동작, ▼ 는 양방향 확장용 자리
- 버튼 취소: 불 켜진 버튼을 한 번 더 누르면 취소 (터미널: c 3 = 3번 호출 취소, cd 3 = 3번 도착지 취소)
    · 취소된 정류장이 지금 목표인데 아직 멀면 -> 다음 할 일(또는 대기 장소)까지 목표를 늘린다
    · 이미 가까우면(COMMIT_DIST_M) -> 그대로 서서 엘리베이터처럼 문을 한 번 열었다 닫고 다음으로 간다
    · 지금 문 열고 서 있는 정류장의 버튼은 이미 처리된 것이라 취소할 게 없다
- 할 일이 없을 때 (IDLE_MODE)
    "park": IDLE_TO_PARK_SEC 동안 호출이 없으면 대기 장소(IDLE_PARK, 길 밖 대기 칸)로 가서 선다
    "home": 대기 정류장(IDLE_HOME)으로 가서 선다 (IDLE_PARK 좌표가 없을 때 쓰는 기본값)
    "stay": 그 자리에서 대기 (loop7 과 같음)
- 도착지 미입력 대기(wait)도 AWAIT_DEST_MAX_SEC 이 지나면 대기 장소로 간다 (차선을 오래 막지 않게)
- 취소된 정류장에 서게 되면 문을 한 번 열었다 닫는다 (대기하러 간 정류장에서는 안 엶)
- 실제 주행 거리(odometry 적분)로 도착 예상 시간을 계산해 GUI 에 보여 준다

실행 (자세한 순서는 찬일2/README.md)
    Autoware 컨테이너(ps_loop)를 띄운 뒤:  bash v4/run_loop8.sh
    직접 실행:  python3 shuttle_v2_loop8.py            # GUI + 터미널 입력
               python3 shuttle_v2_loop8.py --no-gui   # 터미널 입력만
  GUI 가 안 뜨면: python3-tk 설치   (한글이 네모로 나오면: fonts-nanum 설치)

터미널 입력
    1~6       정류장 호출            c 1~6    호출 취소
    d 1~6     차 안 도착지           cd 1~6   도착지 취소
    b         하차벨 (다시 b = 취소)  hold / release  문 잡기 / 놓기
    open      문 열림                close    문 닫힘
    e         비상정지               resume   비상정지 해제
    status    현황                   retry    재시도
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
from autoware_adapi_v1_msgs.srv import ChangeOperationMode, ClearRoute, SetRoutePoints
from autoware_adapi_v1_msgs.msg import RouteState, OperationModeState
import collections
import datetime
import math
import queue
import sys
import threading
import time


def yaw_to_q(yaw_deg):
    h = math.radians(yaw_deg) / 2.0
    return math.sin(h), math.cos(h)


# goal = 정차 자리 (x, y, qz, qw), via = 지나갈 때 경유점 (x, y, yaw_deg), en = RViz 표시용 이름
LOCATIONS = {
    "1": {"name": "정문", "en": "MAIN GATE",
          "goal": (379.257, 886.011, 0.951546, 0.307506), "via": (378.166, 886.798, 144.18)},
    "2": {"name": "양성재", "en": "YANGSEONG",
          "goal": (213.999, 550.838, -0.54348, 0.839422), "via": (214.552, 549.608, -65.75)},
    "3": {"name": "후문", "en": "BACK GATE",
          "goal": (959.052, 289.852, -0.318379, 0.947963), "via": (960.124, 289.041, -37.13)},
    "4": {"name": "도서관남문", "en": "LIB SOUTH",
          "goal": (572.721, 566.217, 0.972186, 0.234212), "via": (571.524, 566.829, 152.91)},
    "5": {"name": "도서관북문", "en": "LIB NORTH",
          "goal": (656.162, 684.456, -0.304989, 0.952356), "via": (657.257, 683.675, -35.52)},
    "6": {"name": "개성재", "en": "GAESEONG",
          "goal": (586.763, 913.988, 0.430549, 0.902567), "via": (587.61, 915.033, 51.0)},
}
LANE_ORDER = ["1", "2", "3", "4", "5", "6"]   # 순환 순서 (끝 다음은 다시 처음)
# 다음 정류장까지 차선 거리(m): circulation_v33d_r1.yaml 의 segments length_m
LEG_M = {"1": 395.5, "2": 1051.1, "3": 544.9, "4": 486.1, "5": 484.0, "6": 444.6}
LOOP_M = sum(LEG_M.values())

# ---------- 대기 장소 ----------
PARK = "P"                    # 대기 장소를 가리키는 특별한 키
IDLE_MODE = "home"            # "park" / "home" / "stay"
IDLE_HOME = "6"               # home 모드에서 갈 정류장. 개성재 = 다음이 정문이라 아침 수요에 가장 빨리 감
# 길 밖 대기 칸(갓길 포켓, 주차 칸) 정차 자세. after = 이 대기 칸이 어느 정류장 다음 구간에 있는지
# 예) IDLE_PARK = {"name": "개성재 뒤 대기칸", "after": "6", "goal": (x, y, qz, qw)}
#   * Autoware 지도에 그 자리 레인렛이 있어야 경로가 잡힌다. 좌표를 넣으면 IDLE_MODE = "park" 로 바꾼다.
IDLE_PARK = None
IDLE_TO_PARK_SEC = 30.0       # 마지막 일을 끝내고 이만큼 호출이 없으면 대기 장소로 간다
AWAIT_DEST_MAX_SEC = 90.0     # 도착지 미입력 대기를 이만큼 하면 대기 장소로 간다

INITIAL_KEY = "1"             # 시작할 때 차가 서 있는 정류장
NO_DEST_POLICY = "wait"       # 도착지 미입력 승객: "wait" = 문 닫고 대기, "loop" = 한 바퀴
REMIND_SEC = 20.0
DWELL_SEC = 3.0               # 정차 시간 (테스트용 3초, 실제로는 10초 이상)
MIN_DWELL_SEC = 2.0           # 문 닫힘 버튼을 눌러도 최소 이만큼은 열어 둔다
ALLOW_STATION_CANCEL = True   # 정류장 호출 취소 허용 (다른 사람 호출을 지울 수 있어서 끌 수도 있음)
COMMIT_DIST_M = 25.0          # 목표 정류장이 이보다 가까우면 취소돼도 목표를 바꾸지 않음 (이미 감속 중)
EST_SPEED = 4.2               # m/s, 도착 예상 시간 계산용 평균 속도 (약 15 km/h)
PASS_RADIUS_M = 6.0
MIN_STOP_DIST_M = 10.0
ROUTE_SET_TIMEOUT_SEC = 8.0
ENGAGE_RETRIES = 5
ENGAGE_RETRY_SEC = 2.0
STATIONARY_WAIT_SEC = 5.0
STATIONARY_SPEED = 0.05
ESTOP_SEND_RETRIES = 3
PROMPT = '\n입력 (호출 1~6 / 도착지 d 1~6 / 취소 c·cd 번호 / b / open close / e resume / status retry): '

# 상태
#   IDLE      할 일 없음 (정류장이나 대기 장소에서 대기, 문 닫힘)
#   STARTING  경로 설정과 자율주행 전환 중
#   MOVING    이동 중
#   DWELL     정류장 정차 중 (문 열림)
#   HALTED    경로 설정이나 전환 실패 -> retry
#   ESTOP     비상정지 -> resume
STATE_KO = {"IDLE": "대기", "STARTING": "출발 준비", "MOVING": "주행 중", "DWELL": "정차 · 문 열림",
            "HALTED": "멈춤 (재시도 필요)", "ESTOP": "비상정지"}


def stops_between(a, b):
    """a에서 b로 갈 때 중간에 지나는 정류장 (a, b 제외). 순환이라 끝을 넘어 돈다."""
    if a not in LANE_ORDER or b not in LANE_ORDER or a == b:
        return []
    ia, ib = LANE_ORDER.index(a), LANE_ORDER.index(b)
    if ia < ib:
        return LANE_ORDER[ia + 1:ib]
    return LANE_ORDER[ia + 1:] + LANE_ORDER[:ib]


def loop_after(a):
    """a 다음 정류장부터 한 바퀴 돌아 a 까지 (a 를 마지막에 포함)"""
    i = LANE_ORDER.index(a)
    return LANE_ORDER[i + 1:] + LANE_ORDER[:i + 1]


def loop_dist(a, b):
    """a 에서 b 까지 순환 방향 차선 거리(m). a == b 면 0"""
    d, k = 0.0, a
    while k != b:
        d += LEG_M[k]
        k = LANE_ORDER[(LANE_ORDER.index(k) + 1) % len(LANE_ORDER)]
    return d


CUM_M = {k: loop_dist(LANE_ORDER[0], k) for k in LANE_ORDER}   # 1번에서 각 정류장까지 거리


def path_vias(frm, target):
    """frm 정류장에서 target 으로 갈 때 경유점으로 넣을 정류장들"""
    if target == PARK:
        a = IDLE_PARK["after"]
        return [] if frm == a else stops_between(frm, a) + [a]
    if target == frm:
        return loop_after(frm)[:-1]      # 같은 정류장으로 돌아오기 = 한 바퀴
    return stops_between(frm, target)


def goal_pose(key):
    x, y, qz, qw = IDLE_PARK["goal"] if key == PARK else LOCATIONS[key]["goal"]
    p = Pose()
    p.position.x, p.position.y, p.position.z = x, y, 0.0
    p.orientation.z, p.orientation.w = qz, qw
    return p


def via_pose(key):
    x, y, yaw = LOCATIONS[key]["via"]
    p = Pose()
    p.position.x, p.position.y, p.position.z = x, y, 0.0
    p.orientation.z, p.orientation.w = yaw_to_q(yaw)
    return p


def kname(key):
    if key == PARK:
        return IDLE_PARK["name"] if IDLE_PARK else "대기 장소"
    return LOCATIONS[key]["name"] if key in LOCATIONS else "-"


class ShuttleNode(Node):
    def __init__(self):
        super().__init__('shuttle_node')

        self.cli_set = self.create_client(SetRoutePoints, '/api/routing/set_route_points')
        self.cli_change = self.create_client(SetRoutePoints, '/api/routing/change_route_points')
        self.cli_clear = self.create_client(ClearRoute, '/api/routing/clear_route')
        self.cli_auto = self.create_client(ChangeOperationMode, '/api/operation_mode/change_to_autonomous')
        self.cli_stop = self.create_client(ChangeOperationMode, '/api/operation_mode/change_to_stop')

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(RouteState, '/api/routing/state', self.route_state_callback, latched)
        self.create_subscription(OperationModeState, '/api/operation_mode/state', self.op_mode_callback, latched)
        self.create_subscription(Odometry, '/localization/kinematic_state', self.pose_callback, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/shuttle/markers', 10)

        self.lock = threading.RLock()
        self.state = "IDLE"
        self.current_route_state = None
        self.op_mode = None
        self.current_pose = None
        self.speed = 0.0
        self.odo = 0.0                     # 지금까지 달린 거리 (속도 적분)
        self.last_odom_t = None
        self.leg_start_odo = 0.0

        # {정류장: {"station": 호출, "dest": 도착지, "t": 처음 눌린 시각}}
        self.requests = {}
        self.bell = False                  # 하차벨: 켜져 있으면 가장 가까운 다음 정류장에 무조건 선다 (정류장 버튼과 별개)
        self.run_until = None
        self.boarded_at = None
        self.dest_since_board = False
        self.door_open = False
        self.await_dest = False
        self.await_since = 0.0
        self.last_remind = 0.0

        self.cur_key = INITIAL_KEY
        self.goal_key = None
        self.leg_stops = []
        self.passed = set()
        self.in_leg = False
        self.changing = False
        self.change_failed = set()
        self.extend_failed = None          # 목표 늘리기에 실패한 목표 (반복 시도 방지)
        self.at_park = False               # 대기 장소에 서 있음
        self.going_idle = False            # 대기 장소/대기 정류장으로 가는 중
        self.idle_since = time.time()

        self.dwell_key = None
        self.dwell_until = 0.0
        self.dwell_start = 0.0
        self.dwell_info = ""

        self.button_held = False
        self.retry_job = None
        self.estop = False
        self.estop_prev = None
        self.estop_epoch = 0               # 비상정지 때마다 +1, 진행 중이던 출발 작업을 끊는 데 씀
        self.log = []
        self.messages = collections.deque(maxlen=8)   # GUI 에 보여 줄 최근 안내

        self.jobs = queue.Queue()
        threading.Thread(target=self.worker_loop, daemon=True).start()
        self.info('셔틀 대기 중... RViz 에서 /shuttle/markers (MarkerArray) 를 추가하세요.')

    # ---------- 안내 ----------
    def _push(self, msg):
        self.messages.append(time.strftime('%H:%M:%S ') + msg)

    def info(self, msg):
        self.get_logger().info(msg)
        self._push(msg)

    def warn(self, msg):
        self.get_logger().warn(msg)
        self._push('[주의] ' + msg)

    def error(self, msg):
        self.get_logger().error(msg)
        self._push('[오류] ' + msg)

    # ---------- 콜백 / 유틸 ----------
    def route_state_callback(self, msg):
        self.current_route_state = msg.state

    def op_mode_callback(self, msg):
        self.op_mode = msg.mode

    def pose_callback(self, msg):
        self.current_pose = msg.pose.pose.position
        self.speed = abs(msg.twist.twist.linear.x)
        now = time.time()
        if self.last_odom_t is not None:
            self.odo += self.speed * min(now - self.last_odom_t, 0.5)
        self.last_odom_t = now

    def pose_xy(self):
        if self.current_pose is None:
            return None
        return (self.current_pose.x, self.current_pose.y)

    @staticmethod
    def dist_via(xy, key):
        x, y, _ = LOCATIONS[key]["via"]
        return math.hypot(x - xy[0], y - xy[1])

    def dist_goal(self, key):
        xy = self.pose_xy()
        if xy is None:
            return float('inf')
        x, y = (IDLE_PARK["goal"][:2] if key == PARK else LOCATIONS[key]["goal"][:2])
        return math.hypot(x - xy[0], y - xy[1])

    def log_event(self, event, key, **extra):
        self.log.append({'time': datetime.datetime.now().isoformat(), 'event': event,
                         'stop': kname(key), **extra})

    def worker_loop(self):
        while True:
            job = self.jobs.get()
            try:
                job()
            except Exception as e:
                self.error(f'작업 처리 중 오류: {e}')
                with self.lock:
                    if not self.estop:
                        self.state = "HALTED"

    def aborted(self, ep):
        return self.estop or ep != self.estop_epoch

    # ---------- 할 일 계산 ----------
    def has_work(self, k):
        return k in self.requests

    def next_target(self, frm):
        for k in loop_after(frm):
            if self.has_work(k):
                return k
        return None

    def add_request(self, k, kind):
        r = self.requests.setdefault(k, {"station": False, "dest": False, "t": time.time()})
        r[kind] = True

    def idle_target(self):
        """할 일이 없을 때 가서 기다릴 곳. 이미 거기 있으면 None"""
        if self.at_park:
            return None
        if IDLE_MODE == "park" and IDLE_PARK:
            return PARK
        if IDLE_MODE in ("park", "home") and IDLE_HOME and self.cur_key != IDLE_HOME:
            return IDLE_HOME
        return None

    # ---------- 도착 예상 (실제 달린 거리 반영) ----------
    def loop_pos(self):
        """순환 노선 위 지금 위치 (1번 정류장에서 잰 거리)"""
        base = CUM_M.get(self.cur_key, 0.0)
        if self.state in ("MOVING", "ESTOP") and self.in_leg and self.goal_key:
            gk = IDLE_PARK["after"] if self.goal_key == PARK else self.goal_key
            leg = loop_dist(self.cur_key, gk) if gk != self.cur_key else LOOP_M
            base += min(max(self.odo - self.leg_start_odo, 0.0), leg)
        return base % LOOP_M

    def eta_sec(self, k):
        d = (CUM_M[k] - self.loop_pos()) % LOOP_M
        if d < 1.0:   # 정류장 k 위치와 겹침: 거기 서 있으면 0, 막 떠났거나 그 뒤 대기칸이면 한 바퀴
            here = self.state in ("IDLE", "DWELL", "STARTING") and self.cur_key == k and not self.at_park
            d = 0.0 if here else LOOP_M
        before = 0
        for s in LANE_ORDER:      # 가는 길에 먼저 설 정류장 수 x 정차 시간
            if s != k and s in self.requests and (CUM_M[s] - self.loop_pos()) % LOOP_M < d:
                before += 1
        return d / EST_SPEED + before * DWELL_SEC

    # ---------- 정류장 호출 ----------
    def station_button(self, k, held=False, direction="up"):
        """direction: "up" = 순환 방향(▲, 지금 운행 방향), "down" = 반대 방향(▼, 양방향 확장용 자리)"""
        if k not in LOCATIONS:
            self.error('알 수 없는 정류장 번호입니다. (1~6)')
            return
        if direction != "up":
            self.info(f'{kname(k)} ▼ 호출: 반대 방향 운행은 아직 준비 중입니다. (지금은 ▲ 방향만 운행)')
            return
        with self.lock:
            state = self.state
            if held:
                self.button_held = True
            if state == "DWELL" and self.dwell_key == k:
                self.dwell_until = max(self.dwell_until, time.time() + DWELL_SEC)
                self.mark_boarding(k)
                here = "dwell"
            elif state == "IDLE" and self.cur_key == k and not self.at_park:
                self.state = "STARTING"
                self.mark_boarding(k)
                here = "idle"
            else:
                self.add_request(k, "station")
                here = None
                eta = self.eta_sec(k)

        if here == "dwell":
            self.info(f'{kname(k)} 호출: 문이 열려 있어 {DWELL_SEC:.0f}초 더 기다립니다.')
            return
        if here == "idle":
            self.info(f'{kname(k)} 호출: 셔틀이 여기 서 있어 문을 엽니다.')
            self.open_here(k)
            return
        self.info(f'{kname(k)} 호출 (도착 예상 약 {int(eta // 60)}분 {int(eta % 60)}초)')
        self.log_event('station_button', k)
        self.kick_if_idle(state)

    def station_cancel(self, k):
        if k not in LOCATIONS:
            return
        if not ALLOW_STATION_CANCEL:
            self.info('정류장 호출은 취소할 수 없게 설정돼 있습니다.')
            return
        with self.lock:
            r = self.requests.get(k)
            ok = bool(r and r["station"])
            if ok:
                r["station"] = False
                if not r["dest"]:
                    del self.requests[k]
        if ok:
            self.info(f'{kname(k)} 호출 취소')
            self.log_event('station_cancel', k)
        else:
            self.info(f'{kname(k)}: 취소할 호출이 없습니다.')
        # 목표가 사라졌으면 tick 의 maybe_goal_canceled 가 처리

    def mark_boarding(self, k):
        self.boarded_at = k
        self.dest_since_board = False

    def kick_if_idle(self, state):
        """대기 중이었으면 출발 작업을 넣는다"""
        if state == "IDLE":
            with self.lock:
                if self.state != "IDLE":
                    return
                self.state = "STARTING"
            self.jobs.put(self.job_next_leg)

    # ---------- 차 안 도착지 ----------
    def dest_button(self, k):
        if k not in LOCATIONS:
            self.error('알 수 없는 정류장 번호입니다. (d 1~6)')
            return
        with self.lock:
            state = self.state
            here = ((state == "DWELL" and self.dwell_key == k) or
                    (state == "IDLE" and self.cur_key == k and not self.at_park))
            released = False
            if not here:
                self.add_request(k, "dest")
                self.dest_since_board = True
                self.await_dest = False
                released = self.run_until is not None
                self.run_until = None
        if here:
            self.info(f'도착지 {kname(k)}: 지금 여기 서 있습니다. 여기서 내리세요.')
            if state == "IDLE":
                self.open_here(k)
            return
        self.info(f'도착지 {kname(k)}' + (' / 한 바퀴 안전장치 해제' if released else ''))
        self.log_event('dest_button', k)
        self.kick_if_idle(state)

    def dest_cancel(self, k):
        if k not in LOCATIONS:
            return
        with self.lock:
            r = self.requests.get(k)
            ok = bool(r and r["dest"])
            if ok:
                r["dest"] = False
                if not r["station"]:
                    del self.requests[k]
                # 남은 도착지가 하나도 없으면 탄 사람이 내릴 곳을 아직 모르는 상태
                if not self.bell and not any(v["dest"] for v in self.requests.values()):
                    self.await_dest = self.state in ("IDLE",) and not self.at_park
                    self.await_since = time.time()
        if ok:
            self.info(f'도착지 {kname(k)} 취소')
            self.log_event('dest_cancel', k)
        else:
            self.info(f'{kname(k)}: 취소할 도착지가 없습니다.')

    # ---------- 차 안 하차벨 / 문 ----------
    def bell_button(self):
        """하차벨 (정류장 버튼과 별개로 동작): 켜면 지금 위치에서 가장 가까운 다음 정류장에 무조건 선다.
        켜진 상태에서 다시 누르면 취소. 정차 중(문 열림)에는 문을 더 열어 둔다."""
        with self.lock:
            st = self.state
            if st == "DWELL":
                self.dwell_until = max(self.dwell_until, time.time() + DWELL_SEC)
                act = "extend"
            elif st in ("MOVING", "STARTING", "IDLE"):
                self.bell = not self.bell
                act = "on" if self.bell else "off"
                if self.bell:
                    self.await_dest = False
            else:
                act = None
        if act == "extend":
            self.info(f'하차벨: 문을 {DWELL_SEC:.0f}초 더 열어 둡니다.')
        elif act == "on":
            self.info('하차벨: 다음 정류장에 정차합니다. (다시 누르면 취소)')
            self.log_event('bell', self.cur_key)
            self.kick_if_idle(st)
        elif act == "off":
            self.info('하차벨 취소')
            self.log_event('bell_cancel', self.cur_key)
        else:
            self.info('하차벨: 지금은 처리할 수 없습니다.')

    def button_release(self):
        with self.lock:
            self.button_held = False

    def door_open_button(self, held=False):
        """문 열림: 정차 중이면 연장, 정류장에서 문 닫고 대기 중이면 다시 연다. 주행 중에는 안 열림"""
        with self.lock:
            st = self.state
            if held and (st == "DWELL" or (st == "IDLE" and not self.at_park)):
                self.button_held = True       # 누르고 있는 동안은 문이 열려 있고 출발하지 않는다
            if st == "DWELL":
                self.dwell_until = max(self.dwell_until, time.time() + DWELL_SEC)
                act = "extend"
            elif st == "IDLE" and not self.at_park:
                self.state = "STARTING"
                act = "open"
            elif st == "ESTOP" and self.speed <= STATIONARY_SPEED:
                self.door_open = True
                act = "emergency"
            else:
                act = None
        if act == "extend":
            self.info('문 열림: 문을 더 열어 둡니다.')
        elif act == "open":
            self.info(f'문 열림: {kname(self.cur_key)}에서 문을 엽니다.')
            self.open_here(self.cur_key, boarding=False)
        elif act == "emergency":
            self.warn('비상정지 중 문 열림 (승객 대피용). 해제하려면 문을 닫아야 합니다.')
        else:
            self.info('주행 중에는 문을 열 수 없습니다.')

    def door_close_button(self):
        with self.lock:
            st = self.state
            now = time.time()
            if st == "DWELL":
                self.button_held = False
                self.dwell_until = max(self.dwell_start + MIN_DWELL_SEC, now)
                act = "close"
            elif st == "ESTOP" and self.door_open:
                self.door_open = False
                act = "estop_close"
            else:
                act = None
        if act == "close":
            self.info('문 닫힘: 곧 문을 닫고 출발합니다.')
        elif act == "estop_close":
            self.info('문 닫힘 (비상정지 중)')

    def open_here(self, k, boarding=True):
        """정류장에 서 있는 상태에서 문 열기"""
        with self.lock:
            self.state = "DWELL"
            self.door_open = True
            self.dwell_key = k
            self.dwell_start = time.time()
            self.dwell_until = self.dwell_start + DWELL_SEC
            self.dwell_info = '문 열림 버튼' if not boarding else '탑승'
            if boarding:
                self.mark_boarding(k)
            self.await_dest = False

    # ---------- 비상정지 ----------
    def estop_press(self):
        with self.lock:
            if self.state == "ESTOP":
                first = False
            else:
                first = True
                self.estop = True
                self.estop_epoch += 1
                self.estop_prev = self.state
                self.state = "ESTOP"
                self.button_held = False
        # 이미 비상정지여도 정지 명령은 다시 보낸다 (확실히 서도록)
        threading.Thread(target=self.send_stop, daemon=True).start()
        if first:
            self.warn('비상정지! 정지 모드로 전환합니다. 해제: resume (차가 서고 문이 닫혀 있어야 함)')
            self.log_event('estop', self.cur_key, prev=self.estop_prev)

    def send_stop(self):
        for i in range(ESTOP_SEND_RETRIES):
            res = self.call(self.cli_stop, ChangeOperationMode.Request(), '비상정지 (정지 모드 전환)', timeout=3.0)
            if res is not None and res.status.success:
                return True
            time.sleep(0.3)
        self.error('정지 모드 전환에 실패했습니다! 시뮬레이터/차량에서 직접 멈추세요.')
        return False

    def estop_release(self):
        with self.lock:
            if self.state != "ESTOP":
                self.info('비상정지 상태가 아닙니다.')
                return
            if self.speed > STATIONARY_SPEED:
                self.info('차가 완전히 선 뒤에 해제할 수 있습니다.')
                return
            prev = self.estop_prev
            if self.door_open and prev != "DWELL":
                self.info('문을 닫은 뒤에 해제할 수 있습니다.')
                return
            self.estop = False
            now = time.time()
            job = None
            if prev == "DWELL":
                self.requests.pop(self.dwell_key, None)   # 비상정지 중 이 정류장에 눌린 버튼은 지금 처리됨
                self.state = "DWELL"
                self.door_open = True
                self.dwell_start = now
                self.dwell_until = now + DWELL_SEC
            elif prev == "IDLE":
                self.state = "IDLE"
                self.idle_since = now
            elif prev == "HALTED":
                self.state = "HALTED"
            elif prev == "MOVING" and self.in_leg:
                self.state = "STARTING"
                job = self.job_resume
            else:
                self.state = "STARTING"
                job = self.retry_job or self.job_next_leg
                self.retry_job = None
        self.info(f'비상정지 해제 -> {STATE_KO.get(self.state, self.state)}')
        self.log_event('estop_release', self.cur_key)
        if job:
            self.jobs.put(job)

    # ---------- 0.5초마다 도는 메인 루프 ----------
    def tick(self):
        now = time.time()
        with self.lock:
            state = self.state
        if state == "ESTOP":
            self.publish_markers()
            return
        if self.in_leg and state in ("MOVING", "STARTING"):
            self.track_passes()

        if state == "MOVING":
            if self.current_route_state == RouteState.ARRIVED and not self.changing:
                with self.lock:
                    self.state = "STARTING"
                self.arrive_at(self.goal_key)
            elif not self.changing:
                self.maybe_retarget()
                if not self.changing:
                    self.maybe_goal_canceled()
        elif state == "DWELL":
            if self.button_held:
                self.dwell_until = max(self.dwell_until, now + DWELL_SEC)
            if now >= self.dwell_until:
                self.finish_dwell()
        elif state == "IDLE":
            if self.requests or self.bell:
                self.kick_if_idle("IDLE")       # 혹시 남은 요청이 있으면 출발
            elif self.await_dest:
                if now - self.last_remind >= REMIND_SEC:
                    self.last_remind = now
                    self.info(f'[안내] {kname(self.cur_key)}에서 대기 중: 내릴 정류장을 눌러 주세요.')
                if now - self.await_since >= AWAIT_DEST_MAX_SEC:
                    with self.lock:
                        self.await_dest = False
                        self.idle_since = 0.0     # 바로 대기 장소로
                    self.info('도착지 입력이 없어 차선을 비우고 대기 장소로 이동합니다.')
            elif now - self.idle_since >= IDLE_TO_PARK_SEC:
                with self.lock:
                    t = self.idle_target() if self.state == "IDLE" else None
                    if t is not None:
                        self.state = "STARTING"
                if t is not None:
                    self.jobs.put(lambda t=t: self.job_go_idle(t))

        self.publish_markers()

    def track_passes(self):
        xy = self.pose_xy()
        if xy is None:
            return
        for i, k in enumerate(self.leg_stops):
            if k in self.passed:
                continue
            if self.dist_via(xy, k) <= PASS_RADIUS_M:
                self.passed.update(self.leg_stops[:i + 1])

    def maybe_retarget(self):
        """가는 길(지금 목표보다 앞)에 할 일이 생긴 정류장이 있으면 그쪽으로 목표를 앞당긴다"""
        xy = self.pose_xy()
        with self.lock:
            for k in self.leg_stops:
                if k in self.passed or k in self.change_failed:
                    continue
                if not (self.has_work(k) or self.bell):     # 하차벨이 켜져 있으면 첫 정류장에 선다
                    continue
                if xy is not None and self.dist_via(xy, k) < MIN_STOP_DIST_M:
                    continue                                # 너무 가까워 못 섬 -> 그다음 정류장
                self.changing = True
                self.jobs.put(lambda k=k: self.job_change(k))
                return

    def maybe_goal_canceled(self):
        """목표 정류장의 버튼이 모두 취소됐으면 다음 할 일(없으면 대기 장소)까지 목표를 늘린다"""
        with self.lock:
            g = self.goal_key
            if (g is None or g == PARK or self.has_work(g) or self.bell
                    or g == self.run_until or g == self.extend_failed):
                return
            if self.dist_goal(g) < COMMIT_DIST_M:
                return                           # 이미 가까움 -> 서서 문만 열었다 닫는다 (arrive_at)
            new = self.next_target(g)
            if new is None and not self.going_idle and IDLE_MODE == "park" and IDLE_PARK:
                new = PARK                       # 할 일이 다 취소됨 -> 바로 대기 장소로
            if new is None:
                return                           # 갈 곳 없음 -> g 에 서서 문 열었다 닫고 대기
            self.changing = True
            self.jobs.put(lambda: self.job_extend(new))

    # ---------- 정류장 도착 / 정차 ----------
    def serve_stop(self, k):
        r = self.requests.pop(k, None)
        if r is None:
            return None
        why = []
        if r["dest"]:
            why.append('내릴 사람')
        if r["station"]:
            self.mark_boarding(k)
            why.append(f'탑승 요청 ({time.time() - r["t"]:.0f}초 기다림)')
            self.log_event('served_station', k, waited_s=round(time.time() - r["t"], 1))
        return ', '.join(why)

    def end_leg(self, k):
        self.cur_key = k
        self.in_leg = False
        self.leg_stops = []
        self.goal_key = None
        self.going_idle = False
        self.extend_failed = None

    def arrive_at(self, k):
        if k == PARK:
            with self.lock:
                self.end_leg(IDLE_PARK["after"])
                self.at_park = True
                self.state = "IDLE"
                self.door_open = False
                self.idle_since = time.time()
            self.info(f'{kname(PARK)}에 도착, 문 닫고 대기합니다.')
            return
        with self.lock:
            loop_end = (k == self.run_until and k not in self.requests and not self.bell)
            if loop_end:
                self.run_until = None
                self.end_leg(k)
        if loop_end:
            self.info(f'{kname(k)}까지 한 바퀴 돌았습니다. 눌린 버튼이 없어 운행을 쉽니다.')
            self.jobs.put(self.job_next_leg)
            return
        with self.lock:
            info = self.serve_stop(k)
            if self.bell:                 # 하차벨로 선 것 -> 벨 끔
                self.bell = False
                info = '하차벨' + (', ' + info if info else '')
            was_idle = self.going_idle
            self.end_leg(k)
            if info is None and was_idle:
                quiet = True              # 대기하러 온 정류장 -> 문 안 엶
            else:
                quiet = False
                if info is None:          # 요청이 취소됐지만 이미 섬 -> 엘리베이터처럼 문을 한 번 열었다 닫는다
                    info = '취소된 요청 (문만 열었다 닫음)'
                self.state = "DWELL"
                self.door_open = True
                self.dwell_key = k
                self.dwell_info = info
                self.dwell_start = time.time()
                self.dwell_until = self.dwell_start + DWELL_SEC
        if quiet:
            self.info(f'{kname(k)} 도착 (요청 없음, 문 열지 않음)')
            self.jobs.put(self.job_next_leg)
            return
        self.info(f'{kname(k)} 정차, 문 열림: {info}. {DWELL_SEC:.0f}초 뒤 출발')

    def finish_dwell(self):
        with self.lock:
            if self.state != "DWELL":
                return
            self.state = "STARTING"
            k = self.dwell_key
            self.dwell_key = None
            self.door_open = False
            warn = self.boarded_at == k and not self.dest_since_board
            if warn:
                if NO_DEST_POLICY == "loop":
                    self.run_until = k
                else:
                    self.await_dest = True
                    self.await_since = self.last_remind = time.time()
            self.boarded_at = None
        self.info(f'{kname(k)} 문 닫힘')
        if warn and NO_DEST_POLICY == "loop":
            self.warn(f'{kname(k)}에서 탄 사람이 도착지를 안 눌렀습니다. 그때까지 한 바퀴 돕니다.')
        elif warn:
            self.warn(f'{kname(k)}에서 도착지가 안 눌렸습니다. 탄 사람은 내릴 정류장을 눌러 주세요.')
        self.jobs.put(self.job_next_leg)

    # ---------- 이동 작업 (작업 스레드) ----------
    def job_next_leg(self):
        ep = self.estop_epoch
        with self.lock:
            if self.aborted(ep):
                return
            frm = self.cur_key
            target = loop_after(frm)[0] if self.bell else self.next_target(frm)   # 하차벨 = 바로 다음 정류장
            if target is None and self.run_until:
                target = self.run_until
            if target is None:
                self.state = "IDLE"
                self.goal_key = None
                self.leg_stops = []
                self.idle_since = time.time()
                idle = True
            else:
                idle = False
                self.goal_key = target
                self.leg_stops = path_vias(frm, target)
                self.passed = set()
                self.change_failed = set()
                self.going_idle = False
        if idle:
            where = kname(PARK) if self.at_park else kname(frm)
            if self.await_dest:
                self.info(f'{where}에서 문을 닫고 도착지 버튼을 기다립니다.')
            else:
                self.info(f'눌린 버튼이 없어 {where}에서 대기합니다.')
            return
        if target == self.run_until and not self.has_work(target):
            self.info(f'도착지를 안 누른 사람이 있을 수 있어 {kname(target)}까지 한 바퀴 돕니다.')
        self.start_leg(target, ep, self.job_next_leg)

    def job_go_idle(self, target):
        ep = self.estop_epoch
        with self.lock:
            if self.aborted(ep) or self.state != "STARTING":
                return
            if self.requests or self.bell:         # 그 사이 호출이 왔으면 그쪽 먼저
                go_work = True
            else:
                go_work = False
                frm = self.cur_key
                self.goal_key = target
                self.leg_stops = path_vias(frm, target)
                self.passed = set()
                self.change_failed = set()
                self.going_idle = True
                self.await_dest = False
        if go_work:
            self.job_next_leg()
            return
        self.info(f'호출이 없어 {kname(target)}(으)로 가서 기다립니다.')
        self.start_leg(target, ep, lambda: self.job_go_idle(target))

    def start_leg(self, target, ep, retry_job):
        ok = self.depart(target, self.leg_stops, ep)
        with self.lock:
            if self.aborted(ep):
                self.retry_job = retry_job         # 비상정지 해제 후 이어서 할 작업
                return
            if ok:
                self.in_leg = True
                self.at_park = False
                self.leg_start_odo = self.odo
                self.state = "MOVING"
                return
        self.halt(retry_job)

    def job_resume(self):
        """비상정지 해제 후 주행 이어 가기 (지나온 정류장은 경유점에서 뺀다)"""
        ep = self.estop_epoch
        if self.current_route_state == RouteState.ARRIVED:
            with self.lock:
                if not self.aborted(ep):
                    self.state = "MOVING"
            return
        if self.current_route_state == RouteState.SET:
            ok = self.engage(ep)
        else:
            with self.lock:
                vias = [k for k in self.leg_stops if k not in self.passed]
                self.leg_stops = vias
                self.passed = set()
            ok = self.depart(self.goal_key, vias, ep)
        with self.lock:
            if self.aborted(ep):
                self.retry_job = self.job_resume
                return
            if ok:
                self.state = "MOVING"
                self.info('주행을 이어 갑니다.')
                return
        self.halt(self.job_resume)

    def job_change(self, k):
        try:
            with self.lock:
                idx = self.leg_stops.index(k) if k in self.leg_stops else None
                wps = [s for s in self.leg_stops[:idx] if s not in self.passed] if idx is not None else []
            if idx is None:
                return
            if self.change_route(k, wps):
                with self.lock:
                    self.goal_key = k
                    self.leg_stops = self.leg_stops[:idx]
                    self.going_idle = False
                if self.bell and not self.has_work(k):
                    self.info(f'하차벨: 다음 정류장 {kname(k)}에 섭니다.')
                else:
                    self.info(f'가는 길의 {kname(k)} 버튼이 눌려 먼저 섭니다.')
            else:
                with self.lock:
                    self.change_failed.add(k)
                self.warn(f'{kname(k)}(으)로 목표를 바꾸지 못했습니다. 이번에는 지나가고 다음 바퀴에 들릅니다.')
        finally:
            self.changing = False

    def job_extend(self, new):
        """목표가 취소됨 -> 지금 목표를 경유점으로 바꾸고 new 까지 목표를 늘린다"""
        try:
            with self.lock:
                old = self.goal_key
                if old is None or self.has_work(old) or self.bell:
                    return                        # 그 사이 다시 눌림
                vias = [s for s in self.leg_stops if s not in self.passed] + [old] + path_vias(old, new)
            if self.change_route(new, vias):
                with self.lock:
                    self.goal_key = new
                    self.leg_stops = vias
                    self.passed = set()
                    self.going_idle = (new == PARK)
                self.info(f'{kname(old)} 요청이 취소되어 {kname(new)}까지 갑니다.')
            else:
                with self.lock:
                    self.extend_failed = old
                self.warn(f'목표를 바꾸지 못했습니다. {kname(old)}에 서서 문만 열었다 닫습니다.')
        finally:
            self.changing = False

    def halt(self, retry_job):
        with self.lock:
            self.retry_job = retry_job
            if self.estop:
                return
            self.state = "HALTED"
        self.error('출발하지 못해 멈췄습니다. Autoware 상태를 확인한 뒤 재시도(retry)하세요.')

    def retry(self):
        with self.lock:
            ok = self.state == "HALTED" and self.retry_job is not None
            if ok:
                job = self.retry_job
                self.retry_job = None
                self.state = "STARTING"
        if not ok:
            self.info('다시 시도할 작업이 없습니다.')
            return
        self.jobs.put(job)

    # ---------- 경로 설정 / 자율주행 전환 ----------
    def call(self, client, req, label, timeout=10.0):
        if not client.wait_for_service(timeout_sec=3.0):
            self.error(f'{label} 서비스를 찾을 수 없습니다.')
            return None
        future = client.call_async(req)
        t0 = time.time()
        while not future.done() and time.time() - t0 < timeout:
            time.sleep(0.05)
        if not future.done():
            self.error(f'{label} 응답 없음')
            return None
        res = future.result()
        if not res.status.success:
            self.warn(f'{label} 실패: {res.status.message}')
        return res

    def make_route_req(self, goal_key, wps):
        req = SetRoutePoints.Request()
        req.header.frame_id = 'map'
        req.header.stamp = self.get_clock().now().to_msg()
        req.goal = goal_pose(goal_key)
        req.waypoints = [via_pose(k) for k in wps]
        return req

    def wait_route(self, states, timeout=ROUTE_SET_TIMEOUT_SEC):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.current_route_state in states:
                return True
            time.sleep(0.1)
        return False

    def depart(self, key, wps, ep):
        via_txt = ' -> '.join(kname(k) for k in wps) or '없음'
        self.info(f'경로 설정: 목표 {kname(key)}, 지나감 {via_txt}')

        if self.current_route_state != RouteState.UNSET:
            if self.op_mode == OperationModeState.AUTONOMOUS:
                self.call(self.cli_stop, ChangeOperationMode.Request(), '정지 모드 전환')
                time.sleep(0.5)
            known = self.current_route_state is not None
            res = self.call(self.cli_clear, ClearRoute.Request(), '경로 지우기')
            if (res is None or not res.status.success) and known:
                return False
            self.wait_route((RouteState.UNSET,), 3.0)
        if self.aborted(ep):
            return False

        res = self.call(self.cli_set, self.make_route_req(key, wps), '경로 설정')
        if res is None or not res.status.success:
            self.error(f'{kname(key)} 경로가 설정되지 않았습니다. 초기 위치가 차선 위인지 확인하세요.')
            return False
        if not self.wait_route((RouteState.SET,)):
            self.error('경로 상태가 SET 이 되지 않았습니다.')
            return False
        return self.engage(ep)

    def change_route(self, key, wps):
        via_txt = ' -> '.join(kname(k) for k in wps) or '없음'
        self.info(f'경로 변경: 목표 {kname(key)}, 지나감 {via_txt}')
        res = self.call(self.cli_change, self.make_route_req(key, wps), '경로 변경')
        if res is None or not res.status.success:
            return False
        self.wait_route((RouteState.SET,))
        return True

    def engage(self, ep):
        if self.aborted(ep):
            return False
        if self.op_mode == OperationModeState.AUTONOMOUS:
            return True
        for attempt in range(1, ENGAGE_RETRIES + 1):
            t0 = time.time()
            while self.speed > STATIONARY_SPEED and time.time() - t0 < STATIONARY_WAIT_SEC:
                time.sleep(0.1)
            if self.aborted(ep):
                return False
            res = self.call(self.cli_auto, ChangeOperationMode.Request(),
                            f'자율주행 전환 ({attempt}/{ENGAGE_RETRIES})', timeout=5.0)
            if res is not None and res.status.success:
                if self.aborted(ep):          # 전환 직전에 비상정지가 눌렸으면 다시 세운다
                    self.send_stop()
                    return False
                self.info('자율주행 모드 전환 성공, 이동 시작')
                return True
            if attempt < ENGAGE_RETRIES:
                time.sleep(ENGAGE_RETRY_SEC)
        return False

    def last_key(self):
        """마지막으로 서거나 지나친 정류장 (화면 표시용)"""
        if self.in_leg:
            for k in reversed(self.leg_stops):
                if k in self.passed:
                    return k
        return self.cur_key

    # ---------- GUI 용 현황 ----------
    def snapshot(self):
        with self.lock:
            now = time.time()
            st = self.state
            reqs = {k: dict(v) for k, v in self.requests.items()}
            etas = {k: self.eta_sec(k) for k in reqs}
            goal = self.goal_key
            nxt_eta = None
            if goal and st in ("MOVING", "STARTING", "ESTOP"):
                nxt_eta = self.dist_goal(goal) / EST_SPEED if goal == PARK else self.eta_sec(goal)
            return {
                "state": st, "state_ko": STATE_KO.get(st, st),
                "here": kname(PARK) if self.at_park else kname(self.last_key()),
                "goal": kname(goal) if goal else None, "goal_eta": nxt_eta,
                "bell": self.bell,
                "door_open": self.door_open,
                "dwell_left": max(0.0, self.dwell_until - now) if st == "DWELL" else None,
                "held": self.button_held,
                "requests": reqs, "etas": etas,
                "await_dest": self.await_dest, "going_idle": self.going_idle,
                "speed_kmh": self.speed * 3.6,
                "messages": list(self.messages),
                "estop_prev": self.estop_prev,
            }

    # ---------- RViz 표시 ----------
    def publish_markers(self):
        stamp = self.get_clock().now().to_msg()
        with self.lock:
            state = self.state
            arr = MarkerArray()

            def mk(ns, mid, mtype, frame='map'):
                m = Marker()
                m.header.frame_id = frame
                m.header.stamp = stamp
                m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
                m.pose.orientation.w = 1.0
                return m

            for i, k in enumerate(LANE_ORDER):
                x, y, qz, qw = LOCATIONS[k]["goal"]
                req = self.requests.get(k)
                lines = [f"{k} {LOCATIONS[k]['en']}"]
                if state == "DWELL" and k == self.dwell_key:
                    rgba = (0.1, 0.85, 0.2, 0.9)
                    left = max(0.0, self.dwell_until - time.time())
                    lines.append(f"DOOR OPEN {left:.0f}s" + (" HOLD" if self.button_held else ""))
                elif state == "IDLE" and k == self.cur_key and not self.at_park:
                    rgba = (0.15, 0.45, 1.0, 0.6)
                    lines.append("DOOR CLOSED" + (" · PRESS DEST" if self.await_dest else " · IDLE"))
                elif k == self.goal_key and state in ("MOVING", "STARTING", "HALTED", "ESTOP"):
                    rgba = (0.15, 0.45, 1.0, 0.9)
                    lines.append("NEXT STOP")
                elif k in self.passed and k in self.leg_stops:
                    rgba = (0.3, 0.3, 0.3, 0.6)
                elif req:
                    rgba = (1.0, 0.85, 0.1, 0.85)
                else:
                    rgba = (0.6, 0.6, 0.6, 0.5)
                if req:
                    lines.append(" + ".join(t for t, on in (("WAITING", req["station"]),
                                                             ("GET OFF", req["dest"])) if on))

                disc = mk('stop_disc', i, Marker.CYLINDER)
                disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = x, y, 0.1
                disc.scale.x = disc.scale.y = 8.0
                disc.scale.z = 0.2
                disc.color.r, disc.color.g, disc.color.b, disc.color.a = rgba
                arr.markers.append(disc)

                arrow = mk('stop_dir', i, Marker.ARROW)
                arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = x, y, 0.4
                arrow.pose.orientation.z, arrow.pose.orientation.w = qz, qw
                arrow.scale.x, arrow.scale.y, arrow.scale.z = 6.0, 1.0, 1.0
                arrow.color.r = arrow.color.g = arrow.color.b = 1.0
                arrow.color.a = 0.9
                arr.markers.append(arrow)

                label = mk('stop_text', i, Marker.TEXT_VIEW_FACING)
                label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, 8.0
                label.scale.z = 5.0
                label.color.r = label.color.g = label.color.b = label.color.a = 1.0
                label.text = "\n".join(lines)
                arr.markers.append(label)

            if IDLE_PARK:
                px, py, _, _ = IDLE_PARK["goal"]
                pk = mk('park', 0, Marker.CUBE)
                pk.pose.position.x, pk.pose.position.y, pk.pose.position.z = px, py, 0.1
                pk.scale.x, pk.scale.y, pk.scale.z = 6.0, 3.0, 0.2
                pk.color.r, pk.color.g, pk.color.b, pk.color.a = 0.6, 0.3, 0.9, 0.6
                arr.markers.append(pk)

            goal = ('PARK' if self.goal_key == PARK else
                    LOCATIONS[self.goal_key]['en'] if self.goal_key in LOCATIONS else '-')
            car = mk('shuttle_status', 0, Marker.TEXT_VIEW_FACING, frame='base_link')
            car.pose.position.z = 6.0
            car.scale.z = 2.5
            if state == "ESTOP":
                car.color.r, car.color.g, car.color.b, car.color.a = 1.0, 0.2, 0.2, 1.0
            else:
                car.color.r, car.color.g, car.color.b, car.color.a = 1.0, 1.0, 0.3, 1.0
            car.text = (("!! EMERGENCY STOP !!" if state == "ESTOP" else f"SHUTTLE {state}")
                        + (f" -> {goal}" if state in ("MOVING", "STARTING") else "")
                        + ("\nPRESS DESTINATION" if self.await_dest else "")
                        + ("\nBELL: NEXT STOP" if self.bell else "")
                        + f"\nrequests {len(self.requests)}")
            arr.markers.append(car)
        self.marker_pub.publish(arr)

    # ---------- 현황 ----------
    def print_status(self):
        s = self.snapshot()
        rows = []
        for k in LANE_ORDER:
            r = s["requests"].get(k)
            if r:
                kinds = '+'.join(t for t, on in (('호출', r["station"]), ('도착지', r["dest"])) if on)
                rows.append(f'    {kname(k)}: {kinds}, 도착 예상 {s["etas"][k]:.0f}초')
        self.info(
            f'[현황] 상태={s["state_ko"]} 위치={s["here"]} 다음={s["goal"] or "-"}'
            + (f' (약 {s["goal_eta"]:.0f}초)' if s["goal_eta"] else '') + '\n'
            f'  문: {"열림" if s["door_open"] else "닫힘"}  속도: {s["speed_kmh"]:.1f} km/h'
            f'  하차벨: {"켜짐 (다음 정류장 정차)" if s["bell"] else "꺼짐"}\n'
            f'  눌린 버튼:\n' + ('\n'.join(rows) if rows else '    없음'))


# ====================== GUI ======================
def build_gui(node):
    """tkinter 버튼 패널. 실패하면 None (터미널 입력만 사용)"""
    try:
        import tkinter as tk
        import tkinter.font as tkfont
    except Exception as e:
        print(f'tkinter 를 불러오지 못했습니다 ({e}). sudo apt install python3-tk')
        return None
    try:
        root = tk.Tk()
    except Exception as e:
        print(f'GUI 창을 열 수 없습니다 ({e}). 터미널 입력만 사용합니다.')
        return None

    root.title('speedwagon 셔틀 버튼 패널')
    fams = set(tkfont.families())
    fam = next((f for f in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans KR', 'UnDotum') if f in fams),
               'TkDefaultFont')
    F = lambda size, w='normal': (fam, size, w)
    LIT, NORMAL = '#FAC775', '#ECECEC'
    STATE_BG = {"IDLE": '#D3D1C7', "STARTING": '#B5D4F4', "MOVING": '#C0DD97', "DWELL": '#FAC775',
                "HALTED": '#F0997B', "ESTOP": '#E24B4A'}

    top = tk.Frame(root, padx=10, pady=8)
    top.pack(fill='x')
    st_lbl = tk.Label(top, text='', font=F(16, 'bold'), padx=10, pady=4)
    st_lbl.pack(side='left')
    spd_lbl = tk.Label(top, text='', font=F(11))
    spd_lbl.pack(side='right')
    info_lbl = tk.Label(root, text='', font=F(13), anchor='w', padx=12, justify='left')
    info_lbl.pack(fill='x')
    notice_lbl = tk.Label(root, text='', font=F(11), fg='#A32D2D', anchor='w', padx=12)
    notice_lbl.pack(fill='x')

    def click_station(k):
        r = node.requests.get(k)
        if r and r["station"]:
            node.station_cancel(k)
        else:
            node.station_button(k, direction="up")

    def click_dest(k):
        r = node.requests.get(k)
        if r and r["dest"]:
            node.dest_cancel(k)
        else:
            node.dest_button(k)

    # 정류장 호출: 엘리베이터 홀 버튼처럼 정류장마다 ▲(순환 방향) ▼(반대 방향, 양방향 확장용)
    st_fr = tk.LabelFrame(root, text='정류장 호출 (정류장 버튼, 다시 누르면 취소)', font=F(11), padx=8, pady=6)
    st_fr.pack(fill='x', padx=10, pady=4)
    st_lbls, up_btns = {}, {}
    for i, k in enumerate(LANE_ORDER):
        cell = tk.Frame(st_fr, bd=1, relief='groove', padx=4, pady=4)
        cell.grid(row=i // 3, column=i % 3, padx=3, pady=3, sticky='ew')
        lbl = tk.Label(cell, text=f'{k} {kname(k)}', font=F(12), width=13, height=2)
        lbl.pack()
        row = tk.Frame(cell)
        row.pack()
        up = tk.Button(row, text='▲', font=F(13), width=4, command=lambda k=k: click_station(k))
        up.pack(side='left', padx=2)
        dn = tk.Button(row, text='▼', font=F(13), width=4, fg='#888780',
                       command=lambda k=k: node.station_button(k, direction="down"))
        dn.pack(side='left', padx=2)
        st_lbls[k], up_btns[k] = lbl, up
    for c in range(3):
        st_fr.columnconfigure(c, weight=1)

    ds_fr = tk.LabelFrame(root, text='내릴 정류장 (차 안 버튼, 다시 누르면 취소)', font=F(11), padx=8, pady=6)
    ds_fr.pack(fill='x', padx=10, pady=4)
    ds_btns = {}
    for i, k in enumerate(LANE_ORDER):
        b = tk.Button(ds_fr, text=f'{k} {kname(k)}', font=F(12), width=13, height=2,
                      command=lambda k=k: click_dest(k))
        b.grid(row=i // 3, column=i % 3, padx=3, pady=3, sticky='ew')
        ds_btns[k] = b
    for c in range(3):
        ds_fr.columnconfigure(c, weight=1)

    car = tk.LabelFrame(root, text='차 안', font=F(11), padx=8, pady=6)
    car.pack(fill='x', padx=10, pady=4)
    bell = tk.Button(car, text='하차벨', font=F(12), width=10, height=2, command=node.bell_button)
    bell.grid(row=0, column=0, padx=3, pady=3, sticky='ew')
    open_b = tk.Button(car, text='◀▶ 문 열림', font=F(12), width=10, height=2)
    open_b.grid(row=0, column=1, padx=3, pady=3, sticky='ew')
    open_b.bind('<ButtonPress-1>', lambda e: node.door_open_button(held=True))
    open_b.bind('<ButtonRelease-1>', lambda e: node.button_release())
    close_b = tk.Button(car, text='▶◀ 문 닫힘', font=F(12), width=10, height=2, command=node.door_close_button)
    close_b.grid(row=0, column=2, padx=3, pady=3, sticky='ew')
    for c in range(3):
        car.columnconfigure(c, weight=1)

    ctl = tk.Frame(root, padx=10, pady=6)
    ctl.pack(fill='x')
    es_b = tk.Button(ctl, text='비상정지', font=F(16, 'bold'), bg='#E24B4A', fg='white',
                     activebackground='#A32D2D', activeforeground='white', height=2, command=node.estop_press)
    es_b.pack(side='left', fill='x', expand=True, padx=3)
    tk.Button(ctl, text='비상정지 해제', font=F(12), height=2, command=node.estop_release).pack(side='left', padx=3)
    tk.Button(ctl, text='재시도', font=F(12), height=2, command=node.retry).pack(side='left', padx=3)
    root.bind('<space>', lambda e: node.estop_press())     # 스페이스바 = 비상정지

    log_box = tk.Listbox(root, height=6, font=F(10))
    log_box.pack(fill='both', expand=True, padx=10, pady=(4, 10))

    last_msgs = []

    def refresh():
        s = node.snapshot()
        st_lbl.config(text=s["state_ko"], bg=STATE_BG.get(s["state"], NORMAL),
                      fg='white' if s["state"] == "ESTOP" else 'black')
        spd_lbl.config(text=f'{s["speed_kmh"]:.1f} km/h  ·  문 {"열림" if s["door_open"] else "닫힘"}')
        if s["state"] == "DWELL":
            line = f'{s["here"]} 정차 중  ·  {s["dwell_left"]:.0f}초 뒤 출발' + (' (문 잡는 중)' if s["held"] else '')
        elif s["goal"]:
            eta = s["goal_eta"]
            line = f'{s["here"]} → {s["goal"]}' + (f'  ·  약 {eta // 60:.0f}분 {eta % 60:.0f}초' if eta else '')
            if s["going_idle"]:
                line += '  (대기하러 가는 중)'
        else:
            line = f'{s["here"]}에서 대기'
        info_lbl.config(text=line)
        notice = ''
        if s["state"] == "ESTOP":
            notice = '비상정지 중: 차가 서고 문이 닫히면 [비상정지 해제]'
        elif s["state"] == "HALTED":
            notice = '출발 실패: Autoware 상태 확인 후 [재시도]'
        elif s["await_dest"]:
            notice = '탄 승객은 내릴 정류장을 눌러 주세요'
        notice_lbl.config(text=notice)
        for k in LANE_ORDER:
            r = s["requests"].get(k)
            eta = s["etas"].get(k)
            on = bool(r and r["station"])
            up_btns[k].config(bg=LIT if on else NORMAL)
            st_lbls[k].config(text=f'{k} {kname(k)}\n' + (f'약 {eta / 60:.0f}분' if on and eta is not None else ' '))
            ds_btns[k].config(bg=LIT if (r and r["dest"]) else NORMAL)
        bell.config(bg=LIT if s["bell"] else NORMAL)
        msgs = s["messages"]
        if msgs != last_msgs:
            log_box.delete(0, 'end')
            for m in msgs:
                log_box.insert('end', m)
            log_box.see('end')
            last_msgs[:] = msgs
        root.after(200, refresh)

    refresh()
    return root


def input_loop(node):
    while rclpy.ok():
        print(PROMPT, end="", flush=True)
        try:
            raw = input().strip().lower()
        except EOFError:
            return
        parts = raw.split()
        if not parts:
            continue
        cmd, arg = parts[0], (parts[1] if len(parts) > 1 else '')
        if raw in ("b", "정차"):
            node.bell_button()
        elif cmd == "hold":
            node.door_open_button(held=True)
        elif cmd == "release":
            node.button_release()
        elif cmd == "open":
            node.door_open_button()
        elif cmd == "close":
            node.door_close_button()
        elif cmd in ("e", "estop", "stop"):
            node.estop_press()
        elif cmd == "resume":
            node.estop_release()
        elif cmd == "retry":
            node.retry()
        elif cmd == "status":
            node.print_status()
        elif cmd == "c":
            node.station_cancel(arg)
        elif cmd == "cd":
            node.dest_cancel(arg)
        elif raw in LOCATIONS:
            node.station_button(raw)
        elif raw.startswith('d'):
            node.dest_button(raw[1:].strip())
        else:
            print('형식이 맞지 않습니다. 호출 1~6, 도착지 d 1~6, 취소 c 번호 / cd 번호, 비상정지 e')


def main(args=None):
    rclpy.init(args=args)
    node = ShuttleNode()
    node.create_timer(0.5, node.tick)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    threading.Thread(target=input_loop, args=(node,), daemon=True).start()

    root = None if '--no-gui' in sys.argv else build_gui(node)
    try:
        if root is not None:
            root.mainloop()               # 창을 닫으면 종료
        else:
            while rclpy.ok():
                time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
