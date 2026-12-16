"""셔틀 판단 로직 (ROS·Autoware 없이 도는 순수 파이썬).

loop8(플래닝 시뮬레이터판: 비상정지·버튼 취소·대기 장소)와 loop8_carla(웹 패널·CARLA 표시)를 합치고
v5 에서 새로 넣은 것:
  - 백엔드 분리: Autoware 와 말하는 부분은 backend_ros.py, CARLA·Autoware 없이 시험하는 건 backend_mock.py
  - 시계 주입: 가짜 시뮬레이터에서 한 시간 운행을 몇 초에 돌릴 수 있게
  - 막힘 감지(watchdog): 정류장이 아닌데 오래 서 있음 / 자율주행이 풀림 / 경로가 사라짐
  - 유턴 판단(uturn gate): 후문 섬·도서관 모서리 유턴 앞에서 맞은편 차가 있으면 기다렸다가 돈다
    (규민 노선 파일 note: "맞은편 차가 안 올 때 돌림 = 판단 쪽 몫")
  - 운행 방식 OPERATION: "demand"(호출 있을 때만, 기존) / "circulate"(호출 없어도 계속 순환)
  - 지표 기록: 정차 오차, 호출 대기 시간, 유턴 대기 시간, 막힘 횟수

상태
  IDLE      할 일 없음 (정류장이나 대기 장소에서 대기, 문 닫힘)
  STARTING  경로 설정과 자율주행 전환 중
  MOVING    이동 중 (유턴 앞에서 기다리는 것도 MOVING, uturn.status = "wait")
  DWELL     정류장 정차 중 (문 열림)
  HALTED    경로 설정이나 전환 실패 -> retry
  ESTOP     비상정지 -> resume
"""
import collections
import math
import os
import queue
import threading
import time

PARK = "P"
STATE_KO = {"IDLE": "대기", "STARTING": "출발 준비", "MOVING": "주행 중", "DWELL": "정차 · 문 열림",
            "HALTED": "멈춤 (재시도 필요)", "ESTOP": "비상정지"}


class Params:
    """조정할 값 모음. Params(DWELL_SEC=10) 처럼 바꿔서 넘긴다."""
    # 운행
    OPERATION = "demand"          # "demand" = 호출 있을 때만 / "circulate" = 호출 없어도 계속 순환
    INITIAL_KEY = "1"
    IDLE_MODE = "park"            # "park" = 길 밖 대기 칸 (없으면 IDLE_HOME) / "home" / "stay" = 제자리
    IDLE_HOME = "1"               # 정문 = 같은 방향 2차로라 서 있어도 뒤차가 옆 차로로 지나감 (개성재는 1차로라 길을 막음)
    IDLE_PARK = None              # config/park.yaml 에서 읽음 {"name", "after", "goal": (x, y, qz, qw)}
    IDLE_TO_PARK_SEC = 30.0
    AWAIT_DEST_MAX_SEC = 90.0
    NO_DEST_POLICY = "wait"       # "wait" = 문 닫고 대기 / "loop" = 한 바퀴
    REMIND_SEC = 20.0
    DWELL_SEC = 5.0
    MIN_DWELL_SEC = 2.0
    DOOR_MOVE_SEC = 2.0           # [12/16] 문이 열리거나 닫히는 데 걸리는 시간. 닫히는 도중 문 열림 -> 다시 열림 (0 이면 예전처럼 바로)
    ALLOW_STATION_CANCEL = True
    COMMIT_DIST_M = 25.0
    EST_SPEED = 4.2               # m/s, 도착 예상 시간용 (CARLA 로그 약 4.18 m/s)
    STOP_OVERHEAD_SEC = 16.0      # 정류장 한 번 서고 떠날 때 더 걸리는 시간 (출발 지연·가속·접근 감속 8→2 km/h).
                                  # 가짜 시뮬레이터에서 잰 값 -> CARLA 기록으로 다시 맞출 것
    PASS_RADIUS_M = 6.0
    MIN_STOP_DIST_M = 10.0
    STATIONARY_SPEED = 0.05
    REOPEN_SPEED = 0.3            # 문을 닫고 떠나려는데 아직 이보다 느리고
    POSE_LOG_SEC = 1.0            # 주행 중 위치 기록 주기 (차로 벗어남 분석용)
    REOPEN_FAR_M = 10.0           # 문 연 자리 기준으로 볼 때도 정류장 목표점에서 이 이상 떨어지면 정류장 아님
    REOPEN_DIST_M = 3.0           # 정류장 목표점에서 이만큼 안이면, 그 정류장 버튼·문열림으로 문을 다시 엶
    ESTOP_SEND_RETRIES = 3
    # 막힘 감지
    WATCHDOG = True
    STUCK_SPEED = 0.2             # m/s 이하면 서 있다고 봄
    STUCK_SEC = 20.0              # 정류장이 아닌데 이만큼 서 있으면 1단계(경로 다시 걸기)
    STUCK_ALERT_SEC = 40.0        # 이만큼이면 2단계(패널에 원격 확인 경고, 주행 상태는 유지)
    DISENGAGE_SEC = 3.0           # 주행 중 자율주행이 이만큼 풀려 있으면 다시 전환 시도
    ROUTE_LOST_SEC = 3.0          # 주행 중 경로가 UNSET 이 이만큼 이어지면 경로 다시 설정
    NEAR_GOAL_M = 7.0             # 목표 이만큼 안에서 서서 도착(ARRIVED)이 안 오면 (규민 handoff: 목표 4.5~6 m 앞 정지 쌍)
    NEAR_GOAL_SEC = 6.0           # 이만큼 기다린 뒤 도착으로 처리 (정지 모드로 세우고 문 엶)
    PLANNER_DEAD_SEC = 3.0        # 자율주행 중 경로 계획 출력(trajectory)이 이만큼 끊기면 멈추고 사람 확인
                                  # (규민 handoff: 새 경로를 넣다 계획 컨테이너가 죽는 경우)
    ROUTE_CHANGE_MIN_SEC = 4.0    # 경로 변경(change_route) 사이 최소 간격. 짧게 연달아 넣으면 계획 쪽이 꼬이거나 죽음
    LEGIT_ALERT_SEC = 90.0        # 이유가 있는 정지(보행자·안전 감시·횡단보도)는 이만큼 지나야 경고 (경로 다시 걸기 안 함)
    # 유턴 판단
    UTURN_GATE = True
    UTURN_APPROACH_M = 25.0       # 유턴 들어가는 점까지 이 거리 안이면 맞은편 확인
    DIRECT_LEGS = "none"  # [sungju 12/15k] "all" = shortest route every leg (run_v5.sh sets it), or set of (from,to)
    DIRECT_ON = {"3-1": ["4"], "3-2": ["4"], "3-5": ["4"], "3-6": ["4"], "6-2": ["1"], "1-4": ["2"], "6-4": ["3"], "5-4": ["3"], "2-6": ["4"], "2-5": ["4"], "2-1": ["4"]}  # [sungju 12/16m] stops kept as vias on shortest legs
    DIRECT_XY = {"3-1": [(512.7, 770.06, 51.3)], "4-1": [(512.7, 770.06, 51.3)], "2-1": [(512.7, 770.06, 51.3)]}  # [sungju 12/16m] extra via points (road 1333, not parking road 1200)
    UTURN_COMMIT_M = 6.0  # [sungju 12/15j] was 3.0: van front (4.7 m ahead of base) must not be in the curve
    UTURN_COMMIT_OLD = 3.0          # 들어가는 점에 이만큼 붙으면 이미 돈다고 보고 안 세움
    UTURN_CHECK_R = 30.0          # 유턴 가운데에서 이 반경 안 물체를 봄
    UTURN_AREA_R = 10.0           # 이 안에 있으면 서 있는 물체도 막는다고 봄 (밖은 움직이는 것만)
    UTURN_MOVING_SPEED = 0.5      # m/s 넘으면 움직이는 물체
    UTURN_CLEAR_SEC = 2.0         # 비고 나서 이만큼 계속 비어야 출발
    UTURN_MAX_WAIT_SEC = 60.0     # 이만큼 기다렸는데 남은 게 서 있는 물체뿐이면 돎, 움직이는 게 있으면 경고
    UTURN_STILL_SPEED = 0.3       # m/s 아래면 서 있다고 셈
    UTURN_PED_STILL_SEC = 15.0    # 유턴 자리 사람·자전거가 이만큼 안 움직이면 길가에 서 있다고 봄
    UTURN_VEH_PARK_SEC = 10.0     # 유턴 자리 차가 이만큼 서 있으면 주차로 봄
    UTURN_UNKNOWN_STILL_SEC = 3.0 # 종류 모르는 물체(콘·기둥·점 잡음)는 이만큼 서 있으면 무시
    EGO_EXCLUDE_R = 4.0           # 자기 차 둘레 물체는 뺌 (스프린터 미러가 객체로 잡히는 문제)

    def __init__(self, **kw):
        for k, v in kw.items():
            if not hasattr(Params, k):
                raise AttributeError(f'알 수 없는 설정 {k}')
            setattr(self, k, v)


class WallClock:
    def now(self):
        return time.time()

    def stamp(self):
        return time.strftime('%H:%M:%S')


class ShuttleCore:
    def __init__(self, route, backend, params=None, clock=None, threaded=True, on_log=None):
        self.R = route
        self.B = backend
        self.P = params or Params()
        self.clock = clock or WallClock()
        self.threaded = threaded
        self.on_log = on_log
        if self.P.INITIAL_KEY not in route.locations:
            raise ValueError(f'INITIAL_KEY {self.P.INITIAL_KEY} 가 노선에 없음')

        self.lock = threading.RLock()
        self.state = "IDLE"
        self.leg_start_odo = 0.0

        self.requests = {}                 # {정류장: {"station": 호출, "dest": 도착지, "t": 처음 눌린 시각}}
        self.bell = False                  # 하차벨: 가장 가까운 다음 정류장에 무조건 선다 (정류장 버튼과 별개)
        self.run_until = None
        self.boarded_at = None
        self.dest_since_board = False
        self.door_open = False
        self.door_phase = "closed"         # opening / open / closing / closed (문이 움직이는 시간)
        self.door_t = 0.0                  # opening·closing 이 끝나는 시각
        self.await_dest = False
        self.await_since = 0.0
        self.last_remind = 0.0

        self.cur_key = self.P.INITIAL_KEY
        self.goal_key = None
        self.leg_stops = []
        self.passed = set()
        self.seg_from = self.cur_key       # 마지막으로 지난 정류장 (구간 경유점 계산 기준, 경로를 다시 넣어도 안 지워짐)
        self.vp_passed = set()             # 이 구간에서 이미 지난 구간 경유점 (정류장, 번호)
        self.last_route_cmd = -1e18
        self.in_leg = False
        self.dwell_xy, self.dwell_xy_key = None, None
        self.changing = False
        self.change_failed = set()
        self.extend_failed = None
        self.at_park = False
        self.going_idle = False            # 대기하러 가는 중 / 순환 운행의 빈 바퀴 (도착해도 문 안 엶)
        self.idle_since = self.now()

        self.dwell_key = None
        self.dwell_until = 0.0
        self.dwell_start = 0.0
        self.dwell_info = ""

        self.button_held = False
        self.retry_job = None
        self.estop = False
        self.estop_prev = None
        self.estop_epoch = 0

        # 막힘 감지
        self.last_tick = None
        self.stuck_t = 0.0
        self.stuck_stage = 0
        self.free_t = 0.0
        self.disengaged_t = 0.0
        self.route_lost_t = 0.0
        self.recovering = False
        self.alert = None                  # 패널에 띄울 경고 (원격 확인 필요)
        self.stop_why = None               # 지금 서 있는 이유 (제어 상태 / Autoware 정지 이유)

        # 유턴
        self.leg_uturns = []               # 이번 구간에서 지날 유턴들
        self.uturn = None                  # 지금 다루는 유턴 {"u":, "status": "check"/"wait"/"go", ...}
        self.hold_on = False               # 유턴 때문에 세워 둠 (backend.set_hold)
        self.hold_release_t = -1e18        # 유턴 대기를 푼 시각 (다시 전환하는 동안 막힘 감지를 쉼)
        self.ext_wait = False              # 여러 대 운행: 승강장 양보로 일부러 기다리는 중 (막힘 아님)
        self.obj_still = {}                # 물체별 서 있은 시간
        self.cur_objs = []

        self.log = []                      # 지표용 사건 기록
        self.msgs = collections.deque(maxlen=60)
        self.msg_seq = 0

        self.jobs = queue.Queue()
        if threaded:
            threading.Thread(target=self.worker_loop, daemon=True).start()
        self.B.log = self._backend_log
        self.info(f'셔틀 대기 중 ({self.kname(self.cur_key)}) · 노선 {route.id} · 운행 {self.P.OPERATION}')

    # ---------- 시간 / 안내 ----------
    def now(self):
        return self.clock.now()

    def _say(self, level, text):
        self.msg_seq += 1
        self.msgs.append({"id": self.msg_seq, "t": self.clock.stamp(), "level": level, "text": text})
        if self.on_log:
            self.on_log(level, text)

    def info(self, t):
        self._say("info", t)

    def warn(self, t):
        self._say("warn", t)

    def error(self, t):
        self._say("error", t)

    def _backend_log(self, level, text):
        self._say(level, text)

    UTURN_KO = {"back_gate_island": "후문 섬 유턴", "library_corner": "도서관 모서리 유턴"}

    def uname(self, u):
        return self.UTURN_KO.get(u["name"], u["name"])

    @staticmethod
    def ro(name):
        """'으로/로' 조사: 받침 없거나 ㄹ 받침이면 '로'"""
        c = name[-1] if name else ''
        if '가' <= c <= '힣':
            jong = (ord(c) - 0xAC00) % 28
            return name + ('로' if jong in (0, 8) else '으로')
        return name + '(으)로'

    def kname(self, key):
        if key == PARK:
            return self.P.IDLE_PARK["name"] if self.P.IDLE_PARK else "대기 장소"
        return self.R.name(key)

    def log_event(self, event, key, **extra):
        self.log.append({"t": round(self.now(), 2), "event": event,
                         "stop": key, "stop_name": self.kname(key) if key else None, **extra})

    # ---------- 작업 실행 ----------
    def worker_loop(self):
        while True:
            self._run_job(self.jobs.get())

    def run_jobs(self):
        """threaded=False 일 때 쌓인 작업을 바로 처리 (가짜 시뮬레이터용)"""
        while True:
            try:
                job = self.jobs.get_nowait()
            except queue.Empty:
                return
            self._run_job(job)

    def _run_job(self, job):
        try:
            job()
        except Exception as e:
            self.error(f'작업 처리 중 오류: {e!r}')
            with self.lock:
                if not self.estop:
                    self.state = "HALTED"

    def spawn(self, fn):
        if self.threaded:
            threading.Thread(target=fn, daemon=True).start()
        else:
            fn()

    def aborted(self, ep):
        return self.estop or ep != self.estop_epoch

    # ---------- 위치 ----------
    def pose_xy(self):
        p = self.B.pose()
        return None if p is None else (p[0], p[1])

    def dist_via(self, xy, key):
        x, y, _ = self.R.locations[key]["via"]
        return math.hypot(x - xy[0], y - xy[1])

    def goal_xy(self, key):
        return self.P.IDLE_PARK["goal"][:2] if key == PARK else self.R.locations[key]["goal"][:2]

    def dist_goal(self, key):
        xy = self.pose_xy()
        if xy is None:
            return float('inf')
        x, y = self.goal_xy(key)
        return math.hypot(x - xy[0], y - xy[1])

    def goal_tuple(self, key):
        return self.P.IDLE_PARK["goal"] if key == PARK else self.R.locations[key]["goal"]

    def via_tuple(self, key):
        return self.R.locations[key]["via"]

    def route_points(self, key, wps):
        """정류장 경유점 + 구간 경유점(노선 파일 via_points). 이미 지난 구간 경유점은 뺌"""
        pts = self.R.waypoints(self.seg_from, wps, key, skip=self.vp_passed)
        if getattr(self.P, "DIRECT_LEGS", "none") == "all":   # [sungju 12/16l] extra via points
            leg = (self.cur_key, key, round(self.leg_start_odo, 1))
            pts = pts + [tuple(v) for j, v in enumerate(self.P.DIRECT_XY.get(f"{self.cur_key}-{key}", []))
                         if leg + (j,) not in getattr(self, "xy_hit", set())]
        return pts

    def path_vias(self, frm, target):
        if target == PARK:
            a = self.P.IDLE_PARK["after"]
            return [] if frm == a else self.R.stops_between(frm, a) + [a]
        if target == frm:
            return self.R.loop_after(frm)[:-1]
        dl = getattr(self.P, "DIRECT_LEGS", "none")   # [sungju 12/15k]
        if dl == "all":
            return list(self.P.DIRECT_ON.get(f"{frm}-{target}", []))
        if dl != "none" and (frm, target) in dl:
            return []          # [sungju 12/15j] shortcut: goal only, Autoware shortest route
        return self.R.stops_between(frm, target)

    # ---------- 할 일 계산 ----------
    def has_work(self, k):
        return k in self.requests

    def next_target(self, frm):
        for k in self.R.loop_after(frm):
            if self.has_work(k):
                return k
        return None

    def add_request(self, k, kind):
        r = self.requests.setdefault(k, {"station": False, "dest": False, "t": self.now()})
        r[kind] = True

    def idle_target(self):
        if self.at_park:
            return None
        P = self.P
        if P.IDLE_MODE == "park" and P.IDLE_PARK:
            return PARK
        if P.IDLE_MODE in ("park", "home") and P.IDLE_HOME and self.cur_key != P.IDLE_HOME:
            return P.IDLE_HOME
        return None

    # ---------- 도착 예상 ----------
    def loop_pos(self):
        R = self.R
        base = R.cum_m.get(self.cur_key, 0.0)
        if self.state in ("MOVING", "ESTOP") and self.in_leg and self.goal_key:
            gk = self.P.IDLE_PARK["after"] if self.goal_key == PARK else self.goal_key
            leg = R.loop_dist(self.cur_key, gk) if gk != self.cur_key else R.loop_m
            base += min(max(self.B.odometer() - self.leg_start_odo, 0.0), leg)
        return base % R.loop_m

    def eta_sec(self, k):
        R = self.R
        pos = self.loop_pos()
        d = (R.cum_m[k] - pos) % R.loop_m
        if d < 1.0:
            here = self.state in ("IDLE", "DWELL", "STARTING") and self.cur_key == k and not self.at_park
            d = 0.0 if here else R.loop_m
        before = sum(1 for s in R.order
                     if s != k and s in self.requests and (R.cum_m[s] - pos) % R.loop_m < d)
        P = self.P
        moving = self.state in ("MOVING", "ESTOP") and self.B.speed() > 0.5
        first = 0.0 if d == 0 else (P.STOP_OVERHEAD_SEC * (0.5 if moving else 1.0))
        return d / P.EST_SPEED + first + before * (P.DWELL_SEC + 2 * max(P.DOOR_MOVE_SEC, 0.0) + P.STOP_OVERHEAD_SEC)

    # ---------- 정류장 호출 ----------
    def station_button(self, k, held=False, direction="up"):
        if k not in self.R.locations:
            self.error(f'알 수 없는 정류장 번호입니다. (1~{len(self.R)})')
            return
        if direction != "up":
            self.info(f'{self.kname(k)} ▼ 호출: 반대 방향 운행은 아직 준비 중입니다. (지금은 ▲ 방향만 운행)')
            return
        with self.lock:
            state = self.state
            if held:
                self.button_held = True
            if state == "DWELL" and self.dwell_key == k:
                self.dwell_until = max(self.dwell_until, self.now() + self.P.DWELL_SEC)
                self.mark_boarding(k)
                here = "dwell_reverse" if self.door_phase == "closing" else "dwell"
            elif state == "IDLE" and self.cur_key == k and not self.at_park:
                self.state = "STARTING"
                self.mark_boarding(k)
                here = "idle"
            elif self.can_reopen(k):
                here = "reopen"
            else:
                self.add_request(k, "station")
                here = None
                eta = self.eta_sec(k)
        if here == "dwell_reverse":
            self.info(f'{self.kname(k)} 호출: 닫히던 문을 다시 엽니다.')
            self.reverse_door_closing()
            return
        if here == "dwell":
            self.info(f'{self.kname(k)} 호출: 문이 열려 있어 {self.P.DWELL_SEC:.0f}초 더 기다립니다.')
            return
        if here == "reopen":
            self.reopen(k, f'{self.kname(k)} 호출', boarding=True)
            return
        if here == "idle":
            self.info(f'{self.kname(k)} 호출: 셔틀이 여기 서 있어 문을 엽니다.')
            self.open_here(k)
            self.log_event('station_button', k, here=True)
            return
        self.info(f'{self.kname(k)} 호출 (도착 예상 약 {int(eta // 60)}분 {int(eta % 60)}초)')
        self.log_event('station_button', k, eta_s=round(eta, 1))
        self.kick_if_idle(state)

    def station_cancel(self, k):
        if k not in self.R.locations:
            return
        if not self.P.ALLOW_STATION_CANCEL:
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
            self.info(f'{self.kname(k)} 호출 취소')
            self.log_event('station_cancel', k)
        else:
            self.info(f'{self.kname(k)}: 취소할 호출이 없습니다.')

    def mark_boarding(self, k):
        self.boarded_at = k
        self.dest_since_board = False

    def kick_if_idle(self, state):
        if state == "IDLE":
            with self.lock:
                if self.state != "IDLE":
                    return
                self.state = "STARTING"
            self.jobs.put(self.job_next_leg)

    # ---------- 차 안 도착지 ----------
    def dest_button(self, k):
        if k not in self.R.locations:
            self.error(f'알 수 없는 정류장 번호입니다. (d 1~{len(self.R)})')
            return
        with self.lock:
            state = self.state
            here = ((state == "DWELL" and self.dwell_key == k) or
                    (state == "IDLE" and self.cur_key == k and not self.at_park))
            reopen = not here and self.can_reopen(k)
            released = False
            if not here and not reopen:
                self.add_request(k, "dest")
                self.dest_since_board = True
                self.await_dest = False
                released = self.run_until is not None
                self.run_until = None
        if reopen:
            self.reopen(k, f'도착지 {self.kname(k)}', boarding=False)
            return
        if here:
            self.info(f'도착지 {self.kname(k)}: 지금 여기 서 있습니다. 여기서 내리세요.')
            if state == "IDLE":
                with self.lock:
                    self.state = "STARTING"
                self.open_here(k, boarding=False)
            return
        self.info(f'도착지 {self.kname(k)}' + (' / 한 바퀴 안전장치 해제' if released else ''))
        self.log_event('dest_button', k)
        self.kick_if_idle(state)

    def dest_cancel(self, k):
        if k not in self.R.locations:
            return
        with self.lock:
            r = self.requests.get(k)
            ok = bool(r and r["dest"])
            if ok:
                r["dest"] = False
                if not r["station"]:
                    del self.requests[k]
                if not self.bell and not any(v["dest"] for v in self.requests.values()):
                    self.await_dest = self.state == "IDLE" and not self.at_park
                    self.await_since = self.now()
        if ok:
            self.info(f'도착지 {self.kname(k)} 취소')
            self.log_event('dest_cancel', k)
        else:
            self.info(f'{self.kname(k)}: 취소할 도착지가 없습니다.')

    # ---------- 차 안 하차벨 / 문 ----------
    def bell_button(self):
        with self.lock:
            st = self.state
            if st == "DWELL":
                self.dwell_until = max(self.dwell_until, self.now() + self.P.DWELL_SEC)
                act = "reverse" if self.door_phase == "closing" else "extend"
            elif st == "IDLE" and not self.at_park and not self.bell:
                self.state = "STARTING"                  # 정류장에 서서 기다리는 중: 여기서 내림
                self.await_dest = False
                act = "here"
            elif st == "HALTED" and self.still_at_stop(self.cur_key):
                self.retry_job = None                    # 출발 실패로 정류장에 서 있음: 문 열림 버튼과 같이 여기서 엶
                self.goal_key, self.leg_stops, self.passed = None, [], set()
                self.in_leg = False
                act = "here_halted"
            elif st in ("MOVING", "STARTING", "IDLE", "HALTED"):
                self.bell = not self.bell
                act = "on" if self.bell else "off"
                if self.bell:
                    self.await_dest = False
            else:
                act = None
        if act == "here_halted":
            self.info(f'하차벨: 출발하지 못해 {self.kname(self.cur_key)}에 서 있어 문을 엽니다. 여기서 내리세요.')
            self.log_event('bell', self.cur_key, here=True, halted=True)
            self.open_here(self.cur_key, boarding=False)
            return
        if act == "here":
            self.info(f'하차벨: {self.kname(self.cur_key)}에 서 있어 문을 엽니다. 여기서 내리세요.')
            self.log_event('bell', self.cur_key, here=True)
            self.open_here(self.cur_key, boarding=False)
            return
        if act == "reverse":
            self.info('하차벨: 닫히던 문을 다시 엽니다.')
            self.reverse_door_closing()
            return
        if act == "extend":
            self.info(f'하차벨: 문을 {self.P.DWELL_SEC:.0f}초 더 열어 둡니다.')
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
        with self.lock:
            st = self.state
            if held and (st == "DWELL" or (st == "IDLE" and not self.at_park)):
                self.button_held = True
            if st == "DWELL" and self.door_phase == "closing":
                act = "reverse"
            elif st == "DWELL":
                self.dwell_until = max(self.dwell_until, self.now() + self.P.DWELL_SEC)
                act = "extend"
            elif st == "IDLE" and not self.at_park:
                self.state = "STARTING"
                act = "open"
            elif st == "ESTOP" and self.B.speed() <= self.P.STATIONARY_SPEED:
                self.door_open = True
                act = "emergency"
            elif self.can_reopen(self.cur_key):
                act = "reopen"
            elif st == "HALTED" and self.still_at_stop(self.cur_key):
                self.retry_job = None                # 문 연 뒤 정차가 끝나면 다음 구간 출발부터 다시
                self.goal_key, self.leg_stops, self.passed = None, [], set()
                self.in_leg = False
                act = "open_halted"
            else:
                act = None
        if act is None:                              # 왜 안 열었는지 기록 (실차 시험에서 원인 찾기용)
            xy = self.pose_xy()
            self.log_event('door_open_refused', self.cur_key, state=st, speed_kmh=round(self.B.speed() * 3.6, 1),
                           dist_goal=round(self.dist_goal(self.cur_key), 2) if self.cur_key not in (None, PARK) else None,
                           moved=(round(math.hypot(xy[0] - self.dwell_xy[0], xy[1] - self.dwell_xy[1]), 2)
                                  if xy and self.dwell_xy else None),
                           passed=sorted(self.passed), at_park=self.at_park)
        if act == "open_halted":
            self.info(f'문 열림: 출발하지 못해 {self.kname(self.cur_key)}에 서 있어 문을 엽니다. 닫으면 다시 출발해 봅니다.')
            self.open_here(self.cur_key, boarding=False)
            if held:
                with self.lock:
                    self.button_held = True
            return
        if act == "reopen":
            self.reopen(self.cur_key, '문 열림', boarding=False)
            if held:
                with self.lock:
                    self.button_held = True
            return
        if act == "reverse":
            self.reverse_door_closing()
            return
        if act == "extend":
            self.info('문 열림: 문을 더 열어 둡니다.')
        elif act == "open":
            self.info(f'문 열림: {self.kname(self.cur_key)}에서 문을 엽니다.')
            self.open_here(self.cur_key, boarding=False)
        elif act == "emergency":
            self.warn('비상정지 중 문 열림 (승객 대피용). 해제하려면 문을 닫아야 합니다.')
        elif st == "ESTOP":
            self.info('문 열림: 비상정지로 멈추는 중이라 아직 열 수 없습니다.')
        elif st == "IDLE" and self.at_park:
            self.info('문 열림: 대기 장소(정류장 아님)라 열 수 없습니다.')
        elif st == "HALTED":
            self.info('문 열림: 정류장이 아닌 곳에서 멈춰 있어 열 수 없습니다. 관리자 확인을 기다려 주세요.')
        elif self.B.speed() <= self.P.REOPEN_SPEED:
            self.info('문 열림: 정류장이 아닌 곳에 잠시 서 있어 열 수 없습니다.')
        else:
            self.info('주행 중에는 문을 열 수 없습니다.')

    def door_close_button(self):
        with self.lock:
            st = self.state
            now = self.now()
            if st == "DWELL":
                self.button_held = False
                self.dwell_until = max(self.dwell_start + self.P.MIN_DWELL_SEC, now)
                act = "close" if self.has_place_to_go() else "close_wait"
            elif st == "ESTOP" and self.door_open:
                self.door_open = False
                act = "estop_close"
            else:
                act = None
        if act == "close":
            self.info('문 닫힘: 곧 문을 닫고 출발합니다.')
        elif act == "close_wait":
            self.info('문 닫힘: 갈 곳(도착지·호출)이 없어 문만 닫고 여기서 기다립니다. 내릴 정류장을 눌러 주세요.')
        elif act == "estop_close":
            self.info('문 닫힘 (비상정지 중). 이제 비상정지 해제를 누를 수 있습니다.')
        elif st == "ESTOP":
            self.info('문 닫힘: 문이 이미 닫혀 있습니다 (비상정지 중).')
        elif st in ("IDLE", "HALTED"):
            self.info('문 닫힘: 문이 이미 닫혀 있습니다.')
        elif self.B.speed() <= self.P.REOPEN_SPEED:
            self.info('문 닫힘: 문이 이미 닫혀 있고 곧 출발합니다.' if st in ("STARTING", "MOVING") and self.goal_key
                      else '문 닫힘: 문이 이미 닫혀 있습니다.')
        else:
            self.info('문 닫힘: 주행 중이라 문이 이미 닫혀 있습니다.')

    def start_door_open(self):
        """문 열기 시작 (lock 잡은 채로 부름). 다 열린 뒤부터 정차 시간을 셈"""
        now = self.now()
        mv = max(self.P.DOOR_MOVE_SEC, 0.0)
        self.door_phase = "opening" if mv > 0 else "open"
        self.door_t = now + mv
        self.dwell_until = now + mv + self.P.DWELL_SEC

    def reverse_door_closing(self):
        """닫히는 중인 문을 다시 엶 (엘리베이터처럼). 닫힌 만큼만 다시 열리는 데 걸림"""
        with self.lock:
            if self.state != "DWELL" or self.door_phase != "closing":
                return
            now = self.now()
            closed_part = max(0.0, self.P.DOOR_MOVE_SEC - (self.door_t - now))
            self.door_phase, self.door_t = "opening", now + closed_part
            self.dwell_until = self.door_t + self.P.DWELL_SEC
            k = self.dwell_key
        self.info(f'문 열림: 닫히던 문을 {self.kname(k)}에서 다시 엽니다.')
        self.log_event('door_reverse', k)

    def open_here(self, k, boarding=True):
        with self.lock:
            self.state = "DWELL"
            self.door_open = True
            self.dwell_key = k
            self.dwell_xy, self.dwell_xy_key = self.pose_xy(), k   # 실제로 선 자리 (다시 열기 판단 기준)
            self.dwell_start = self.now()
            self.start_door_open()
            self.dwell_info = '탑승' if boarding else '문 열림 버튼'
            if boarding:
                self.mark_boarding(k)
            self.await_dest = False
            bell_was = self.bell
            self.bell = False                        # 버스처럼: 정류장에서 문이 열리면 하차벨은 꺼짐 (여기서 내릴 수 있었으니)
        if bell_was:
            self.info('하차벨: 여기서 문이 열려 하차벨을 껐습니다. (다음 정류장에서도 내리려면 다시 누르세요)')
            self.log_event('bell_cleared', k, why='door_open_here')

    # ---------- 비상정지 ----------
    def estop_press(self):
        with self.lock:
            first = self.state != "ESTOP"
            if first:
                self.estop = True
                self.estop_epoch += 1
                self.estop_prev = self.state
                self.state = "ESTOP"
                self.button_held = False
                self.hold_on = False       # 해제 뒤 유턴 판단을 처음부터 다시
                if self.uturn:
                    self.uturn["status"] = "check"
        self.spawn(self.send_stop)          # 이미 비상정지여도 정지 명령은 다시 보낸다
        if first:
            self.warn('비상정지! 정지 모드로 전환합니다. 해제: resume (차가 서고 문이 닫혀 있어야 함)')
            self.log_event('estop', self.cur_key, prev=self.estop_prev)

    def can_reopen(self, k):
        """방금 문을 닫고 떠나려는데(출발 준비·막 출발) 아직 그 정류장에 서 있음"""
        if self.state not in ("STARTING", "MOVING") or self.at_park or k != self.cur_key or self.passed:
            return False
        return self.still_at_stop(k)

    def still_at_stop(self, k):
        """정류장 k 목표점 근처(REOPEN_DIST_M)에 거의 서 있음"""
        if k is None or k == PARK or self.at_park or self.B.speed() > self.P.REOPEN_SPEED:
            return False
        if self.dist_goal(k) <= self.P.REOPEN_DIST_M:
            return True
        # 목표점에서 좀 떨어져 섰더라도(실차·Autoware 정차 오차) 방금 그 정류장에서 문 열었던 자리에서 안 움직였으면 같은 정류장
        xy = self.pose_xy()
        return (self.dwell_xy_key == k and self.dwell_xy is not None and xy is not None
                and math.hypot(xy[0] - self.dwell_xy[0], xy[1] - self.dwell_xy[1]) <= self.P.REOPEN_DIST_M
                and self.dist_goal(k) <= self.P.REOPEN_FAR_M)

    def reopen(self, k, why, boarding):
        """출발을 멈추고 같은 정류장에서 문을 다시 엶 (버스처럼). 눌린 요청은 그대로 두고 다시 정차부터"""
        with self.lock:
            self.estop_epoch += 1                    # 진행 중인 출발 작업 취소
            self.in_leg = False
            self.goal_key, self.leg_stops, self.passed = None, [], set()
            self.state = "STARTING"
        self.send_stop()
        self.info(f'{why}: 아직 {self.kname(k)}에 서 있어 문을 다시 엽니다.')
        self.log_event('reopen', k, why=why)
        self.open_here(k, boarding=boarding)

    def has_place_to_go(self):
        """문을 닫으면 출발하는지 (다른 정류장 요청·하차벨·한 바퀴·순환)"""
        here = self.dwell_key if self.state == "DWELL" else self.cur_key
        return (self.bell or self.run_until is not None or self.P.OPERATION == "circulate"
                or any(k != here for k in self.requests))

    def send_stop(self):
        for _ in range(self.P.ESTOP_SEND_RETRIES):
            if self.B.stop():
                return True
            if self.threaded:
                time.sleep(0.3)
        self.error('정지 모드 전환에 실패했습니다! 시뮬레이터/차량에서 직접 멈추세요.')
        return False

    def estop_release(self):
        with self.lock:
            if self.state != "ESTOP":
                self.info('비상정지 상태가 아닙니다.')
                return
            if self.B.speed() > self.P.STATIONARY_SPEED:
                self.info('차가 완전히 선 뒤에 해제할 수 있습니다.')
                return
            prev = self.estop_prev
            if self.door_open and prev != "DWELL":
                self.info('문을 닫은 뒤에 해제할 수 있습니다.')
                return
            self.estop = False
            now = self.now()
            job = None
            if prev == "DWELL":
                self.requests.pop(self.dwell_key, None)
                self.state = "DWELL"
                self.door_open = True
                self.door_phase, self.door_t = "open", now
                self.dwell_start = now
                self.dwell_until = now + self.P.DWELL_SEC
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

    # ---------- 주기 루프 (0.5초) ----------
    def log_pose(self, now):
        """1초마다 차 위치를 기록에 남김 (움직일 때만). 나중에 차로 가운데선에서 얼마나 벗어났는지 보는 용도"""
        if now - getattr(self, "_pose_log_t", -1e18) < self.P.POSE_LOG_SEC or self.B.speed() < 0.3:
            return
        p = self.B.pose()
        if p is None:
            return
        self._pose_log_t = now
        self.log_event('pose', self.goal_key, x=round(p[0], 2), y=round(p[1], 2),
                       yaw=round(p[2], 1) if len(p) > 2 else None, v=round(self.B.speed(), 2))

    def tick(self):
        now = self.now()
        if not getattr(self, "_start_key_done", False):   # [sungju 12/16n] start stop from the real pose
            xy = self.pose_xy()
            if xy is not None:
                self._start_key_done = True
                with self.lock:
                    free = self.state == "IDLE" and not self.in_leg and not self.requests
                if free and not os.environ.get("SHUTTLE_INITIAL_KEY"):
                    best = min(self.R.order, key=lambda k: math.hypot(self.R.locations[k]["goal"][0] - xy[0],
                                                                   self.R.locations[k]["goal"][1] - xy[1]))
                    d = math.hypot(self.R.locations[best]["goal"][0] - xy[0], self.R.locations[best]["goal"][1] - xy[1])
                    if d <= 15.0 and best != self.cur_key:
                        with self.lock:
                            self.cur_key = best
                            self.seg_from = best
                        self.info(f"start stop from position: {self.kname(best)} ({d:.1f} m)")
        dt = 0.0 if self.last_tick is None else min(now - self.last_tick, 2.0)
        self.last_tick = now
        with self.lock:
            state = self.state
        self.log_pose(now)
        if state == "ESTOP":
            return
        if state == "HALTED":
            self.check_halt_clear(now)
        if self.P.UTURN_GATE:                  # 물체가 얼마나 서 있었는지 늘 세어 둠 (주차 차 판단용)
            self.cur_objs = self.B.objects()
            self.track_objects(self.cur_objs, dt)
        if self.in_leg and state in ("MOVING", "STARTING"):
            self.track_passes()

        if state == "MOVING":
            if self.B.route_state() == "ARRIVED" and not self.changing and not self.recovering:
                with self.lock:
                    self.state = "STARTING"
                self.arrive_at(self.goal_key)
                return
            if self.P.UTURN_GATE:
                self.uturn_gate(dt)
            if self.P.WATCHDOG:
                self.watchdog(dt)
            if not self.changing and not self.recovering:
                self.maybe_retarget()
                if not self.changing:
                    self.maybe_goal_canceled()
        elif state == "DWELL":
            if self.button_held:
                self.dwell_until = max(self.dwell_until, now + self.P.DWELL_SEC)
                if self.door_phase == "closing":
                    self.reverse_door_closing()
            if self.door_phase == "opening" and now >= self.door_t:
                with self.lock:
                    self.door_phase = "open"
            if self.door_phase == "open" and now >= self.dwell_until:
                if self.P.DOOR_MOVE_SEC <= 0:
                    self.finish_dwell()
                else:
                    with self.lock:
                        self.door_phase, self.door_t = "closing", now + self.P.DOOR_MOVE_SEC
                    self.info(f'{self.kname(self.dwell_key)} 문이 닫힙니다. (닫히는 동안 문 열림을 누르면 다시 열림)')
            elif self.door_phase == "closing" and now >= self.door_t:
                self.finish_dwell()
        elif state == "IDLE":
            if self.requests or self.bell or (self.P.OPERATION == "circulate" and not self.await_dest):
                self.kick_if_idle("IDLE")
            elif self.await_dest:
                if now - self.last_remind >= self.P.REMIND_SEC:
                    self.last_remind = now
                    self.info(f'[안내] {self.kname(self.cur_key)}에서 대기 중: 내릴 정류장을 눌러 주세요.')
                if now - self.await_since >= self.P.AWAIT_DEST_MAX_SEC:
                    with self.lock:
                        self.await_dest = False
                        self.idle_since = -1e18
                        go = self.idle_target() is not None
                    self.info('도착지 입력이 없어 차선을 비우고 대기 장소로 이동합니다.' if go
                              else '도착지 입력이 없어 안내를 멈추고 여기서 호출을 기다립니다.')
            elif now - self.idle_since >= self.P.IDLE_TO_PARK_SEC:
                with self.lock:
                    t = self.idle_target() if self.state == "IDLE" else None
                    if t is not None:
                        self.state = "STARTING"
                if t is not None:
                    self.jobs.put(lambda t=t: self.job_go_idle(t))

    def track_passes(self):
        xy = self.pose_xy()
        if xy is None:
            return
        if getattr(self.P, "DIRECT_LEGS", "none") == "all" and self.goal_key:   # [sungju 12/16l]
            if not hasattr(self, "xy_hit"):
                self.xy_hit = set()
            for j, (x, y, _) in enumerate(self.P.DIRECT_XY.get(f"{self.cur_key}-{self.goal_key}", [])):
                if math.hypot(x - xy[0], y - xy[1]) <= 12.0:
                    self.xy_hit.add((self.cur_key, self.goal_key, round(self.leg_start_odo, 1), j))
        for i, k in enumerate(self.leg_stops):
            if k in self.passed:
                continue
            if self.dist_via(xy, k) <= self.P.PASS_RADIUS_M:
                self.passed.update(self.leg_stops[:i + 1])
                if self.seg_from != k:
                    self.seg_from, self.vp_passed = k, set()
        for j, (x, y, _) in enumerate(self.R.seg_vias.get(self.seg_from, [])):
            if (self.seg_from, j) not in self.vp_passed and math.hypot(x - xy[0], y - xy[1]) <= self.P.PASS_RADIUS_M:
                self.vp_passed.update((self.seg_from, i) for i in range(j + 1))
                self.log_event('pass_via_point', self.seg_from, idx=j)

    def maybe_retarget(self):
        if not self.route_cmd_ok():
            return
        xy = self.pose_xy()
        with self.lock:
            for k in self.leg_stops:
                if k in self.passed or k in self.change_failed:
                    continue
                if not (self.has_work(k) or self.bell):
                    continue
                if xy is not None and self.dist_via(xy, k) < self.P.MIN_STOP_DIST_M:
                    continue
                self.changing = True
                self.jobs.put(lambda k=k: self.job_change(k))
                return

    def maybe_goal_canceled(self):
        if not self.route_cmd_ok():
            return
        with self.lock:
            g = self.goal_key
            if (g is None or g == PARK or self.has_work(g) or self.bell
                    or g == self.run_until or g == self.extend_failed):
                return
            if self.going_idle and self.next_target(g) is None:
                return                           # 대기하러 가는 중 / 빈 순환 바퀴
            if self.dist_goal(g) < self.P.COMMIT_DIST_M:
                return
            new = self.next_target(g)
            if new is None and not self.going_idle and self.P.IDLE_MODE == "park" and self.P.IDLE_PARK:
                new = PARK
            if new is None:
                return
            self.changing = True
            self.jobs.put(lambda: self.job_extend(new))

    # ---------- 막힘 감지 ----------
    def watchdog(self, dt):
        P = self.P
        # 0) 경로 계획이 죽음: 제어가 마지막 경로를 계속 따라갈 수 있어 위험 -> 바로 정지 모드, 사람이 Autoware 확인 후 재시도
        age = self.B.planner_age() if hasattr(self.B, "planner_age") else None
        if age is not None and age >= P.PLANNER_DEAD_SEC and self.B.is_autonomous():
            self.spawn(self.send_stop)
            self.alert = f'경로 계획 출력이 {age:.0f}초째 없음: Autoware(계획 컨테이너)가 죽었을 수 있음'
            self.log_event('watchdog_planner_dead', self.goal_key, age_s=round(age, 1))
            self.halt(self.job_resume, self.alert + '. 다시 띄운 뒤 재시도(retry)하면 남은 정류장으로 경로를 다시 겁니다.')
            return
        if self.changing or self.recovering:
            return
        # 1) 자율주행이 풀림 (유턴 대기 중·대기를 막 푼 뒤 10초는 뺌: 일부러 정지 모드를 쓰므로)
        grace = self.now() - self.hold_release_t < 10.0
        if not self.B.is_autonomous() and not self.hold_on and not grace:
            self.disengaged_t += dt
            if self.disengaged_t >= P.DISENGAGE_SEC:
                self.disengaged_t = 0.0
                self.warn('주행 중 자율주행이 풀렸습니다. 다시 전환합니다.')
                self.log_event('watchdog_disengaged', self.goal_key)
                self.recovering = True
                self.jobs.put(self.job_reengage)
                return
        else:
            self.disengaged_t = 0.0
        # 2) 경로가 사라짐
        if self.B.route_state() == "UNSET":
            self.route_lost_t += dt
            if self.route_lost_t >= P.ROUTE_LOST_SEC:
                self.route_lost_t = 0.0
                self.warn('주행 중 경로가 사라졌습니다. 남은 정류장으로 경로를 다시 겁니다.')
                self.log_event('watchdog_route_lost', self.goal_key)
                self.recovering = True
                self.jobs.put(self.job_resume)
                return
        else:
            self.route_lost_t = 0.0
        # 3) 정류장이 아닌데 오래 서 있음 (유턴 대기 중은 뺌)
        if self.hold_on or self.ext_wait or grace or self.B.speed() > P.STUCK_SPEED:
            if self.stuck_stage:
                if not self.hold_on:
                    self.info('다시 움직입니다.')
                self.log_event('watchdog_unstuck', self.goal_key, stuck_s=round(self.stuck_t, 1))
                if self.stuck_stage >= 2:
                    self.alert = None          # 막힘 경고만 지움 (유턴 경고는 유턴 쪽에서)
            self.stuck_t, self.stuck_stage, self.stop_why, self.free_t = 0.0, 0, None, 0.0
            return
        self.stuck_t += dt
        why = self.stop_reason()
        g = self.goal_key
        if (g is not None and self.stuck_t >= P.NEAR_GOAL_SEC and not self.hold_on and not self.changing
                and (why is None or why in self.NEAR_GOAL_OK) and self.dist_goal(g) <= P.NEAR_GOAL_M):
            d = self.dist_goal(g)
            self.warn(f'{self.kname(g)} {d:.1f} m 앞에서 섰는데 도착 신호가 없습니다. 도착으로 처리합니다.')
            self.log_event('arrive_near', g, dist_m=round(d, 2), why=why)
            self.spawn(self.send_stop)
            with self.lock:
                self.state = "STARTING"
            self.arrive_at(g)
            return
        if why:                                # 이유가 있는 정지: 경로를 다시 걸어도 소용없고 위험할 수 있음
            self.free_t = 0.0
            if why != self.stop_why:
                self.stop_why = why
                self.info(f'정지 이유: {why}')
                self.log_event('stop_reason', self.goal_key, why=why)
            if self.stuck_t >= P.LEGIT_ALERT_SEC and self.stuck_stage < 2:
                self.stuck_stage = 2
                self.alert = f'{why} 때문에 {P.LEGIT_ALERT_SEC:.0f}초 넘게 서 있음: 원격 확인 필요'
                self.warn(self.alert)
                self.log_event('watchdog_stuck', self.goal_key, stage=2, why=why)
            return
        self.stop_why = None
        self.free_t += dt
        if self.free_t >= P.STUCK_SEC and self.stuck_stage == 0:
            self.stuck_stage = 1
            self.warn(f'정류장이 아닌 곳에서 {P.STUCK_SEC:.0f}초째 서 있습니다. 경로를 다시 걸어 봅니다.')
            self.log_event('watchdog_stuck', self.goal_key, stage=1)
            self.changing = True
            self.jobs.put(self.job_reroute)
        elif self.stuck_t >= P.STUCK_ALERT_SEC and self.stuck_stage == 1:
            self.stuck_stage = 2
            self.alert = f'{P.STUCK_ALERT_SEC:.0f}초 넘게 서 있음: 앞을 막은 물체나 Autoware 상태를 확인하세요'
            self.error(self.alert)
            self.log_event('watchdog_stuck', self.goal_key, stage=2)

    # 목표 앞에서 이 이유로 서 있으면 도착으로 처리해도 됨 (Autoware 가 목표 앞 정지선·주차 판단으로 세운 경우)
    NEAR_GOAL_OK = ("목표 앞 정지", "앞 장애물")
    # 제어·Autoware 가 차를 세운 이유 (막힘과 구분)
    CONTROL_STOP = {"BRAKE": "안전 감시 감속", "EMERGENCY": "안전 감시 비상정지", "HOLD": "안전 감시 정지 유지"}
    FACTOR_KO = {"crosswalk": "횡단보도", "walkway": "보도", "intersection": "교차로", "traffic-signal": "신호",
                 "traffic_light": "신호", "stop-sign": "정지선", "obstacle-stop": "앞 장애물", "obstacle_stop": "앞 장애물",
                 "obstacle-cruise": "앞 차", "run-out": "튀어나오는 물체", "dynamic-obstacle-stop": "움직이는 물체",
                 "surrounding-obstacle-check": "차 주변 물체", "avoidance": "회피 대기", "static-obstacle-avoidance": "회피 대기",
                 "blind-spot": "사각지대", "occlusion": "가려진 곳", "detection-area": "감지 구역", "merge": "합류",
                 "goal": "목표 앞 정지", "goal-planner": "목표 앞 정지", "pull-over": "목표 앞 정지"}

    def stop_reason(self):
        """지금 차가 서 있는 이유가 있으면 그 이름 (없으면 None = 원인 모를 정지)"""
        c = self.B.control_state()
        if c and c.get("state") in self.CONTROL_STOP:
            r = self.CONTROL_STOP[c["state"]]
            return r + (f' ({c["reason"]})' if c.get("reason") else '')
        f = self.B.stop_factors()
        if f:
            return ', '.join(dict.fromkeys(self.FACTOR_KO.get(x, x) for x in f))
        return None

    def job_reroute(self):
        """막힘 1단계: 같은 목표로 경로를 다시 건다 (경로 계획이 꼬였을 때 풀리는 경우가 있음)"""
        try:
            with self.lock:
                g = self.goal_key
                vias = [k for k in self.leg_stops if k not in self.passed]
            if g is None:
                return
            ok, msg = self.B.change_route(self.goal_tuple(g), self.route_points(g, vias))
            if ok:
                with self.lock:
                    self.leg_stops, self.passed = vias, set()
                self.info('경로를 다시 걸었습니다.')
            else:
                self.warn(f'경로 다시 걸기 실패: {msg}')
        finally:
            self.changing = False

    def job_reengage(self):
        ep = self.estop_epoch
        try:
            ok = self.B.engage(lambda: self.aborted(ep))
            if self.aborted(ep):
                return
            if ok:
                self.info('자율주행으로 다시 전환했습니다.')
            else:
                self.halt(self.job_resume)
        finally:
            self.recovering = False

    # ---------- 유턴 판단 ----------
    # 물체 종류 (인지 결과 label). 카메라·GT 인지면 종류가 오고, LiDAR 클러스터링만 쓰면 전부 unknown
    VEHICLES = {"car", "truck", "bus", "trailer"}
    PEOPLE = {"pedestrian", "bicycle", "motorcycle"}
    CLS_KO = {"car": "차", "truck": "트럭", "bus": "버스", "trailer": "트레일러", "pedestrian": "사람",
              "bicycle": "자전거", "motorcycle": "오토바이", "unknown": "물체"}

    def track_objects(self, objs, dt):
        """물체마다 얼마나 오래 서 있었는지 센다 (주차된 차 / 잠깐 선 차 구분)"""
        now = self.now()
        for o in objs:
            key = o.get("id") or f'{round(o["x"])},{round(o["y"])}'
            o["_key"] = key
            rec = self.obj_still.get(key)
            if rec is None:
                inh = 0.0   # [sungju 12/15 re-ID] clustering gives a still object a new id -> inherit still time
                for r0 in self.obj_still.values():
                    if "x" in r0 and math.hypot(r0["x"] - o["x"], r0["y"] - o["y"]) < 1.5:
                        inh = max(inh, r0["still"])
                rec = self.obj_still[key] = {"still": inh, "seen": now}
            rec["x"], rec["y"] = o["x"], o["y"]
            if o.get("speed", 0.0) < self.P.UTURN_STILL_SPEED:
                rec["still"] += dt
            else:
                rec["still"] = 0.0
            rec["seen"] = now
        for k in [k for k, r in self.obj_still.items() if now - r["seen"] > 5.0]:
            del self.obj_still[k]

    def uturn_judge(self, u, dt):
        """유턴을 막는 물체 목록 [(물체, 까닭, 움직이는가)].
        대부분은 돈다. 기다리는 경우는 셋뿐:
          ① 움직이는 물체가 유턴 자리 안에 있거나 그쪽으로 다가옴 (맞은편 차, 지나가는 자전거)
          ② 유턴 자리 안의 사람·자전거·오토바이 (언제든 움직일 수 있음). 단 UTURN_PED_STILL_SEC 넘게 서 있으면
             길가에 서 있는 사람으로 보고 돈다 (정말 길 위에 있으면 Autoware 장애물 정지가 막음)
          ③ 유턴 자리 안에 막 선 차 (신호·양보로 잠깐 선 차일 수 있음). UTURN_VEH_PARK_SEC 넘게 서 있으면 주차로 봄
        종류를 모르는 물체(콘, 기둥, 건물 점)는 서 있으면 UTURN_UNKNOWN_STILL_SEC 뒤 무시"""
        P = self.P
        pose = self.B.pose()
        ego = None if pose is None else pose[:2]
        mx, my = u["mid"]
        d_ego = math.hypot(ego[0] - mx, ego[1] - my) if ego else 0.0
        objs = self.cur_objs
        out = []
        for o in objs:
            d_mid = math.hypot(o["x"] - mx, o["y"] - my)
            if d_mid > P.UTURN_CHECK_R:
                continue
            if ego is not None and math.hypot(o["x"] - ego[0], o["y"] - ego[1]) < P.EGO_EXCLUDE_R:
                continue
            if pose is not None and "vx" in o and d_mid > d_ego and o.get("speed", 0.0) > P.UTURN_MOVING_SPEED:
                hx, hy = math.cos(math.radians(pose[2])), math.sin(math.radians(pose[2]))
                if (o["vx"] * hx + o["vy"] * hy) / o["speed"] > 0.5:
                    continue                               # 뒤에서 같은 방향으로 따라오는 차 (줄 선 차)
            cls = o.get("cls", "unknown")
            ko = self.CLS_KO.get(cls, "물체")
            spd = o.get("speed", 0.0)
            still = self.obj_still[o["_key"]]["still"]
            if spd > P.UTURN_MOVING_SPEED:
                if "vx" in o:
                    approaching = o["vx"] * (mx - o["x"]) + o["vy"] * (my - o["y"]) > 0
                else:
                    approaching = True                     # 방향을 모르면 다가온다고 봄
                if d_mid < P.UTURN_AREA_R or approaching:
                    out.append((o, f'움직이는 {ko}', True))
                continue
            if d_mid >= P.UTURN_AREA_R:
                continue                                   # 멀리 서 있는 것은 상관없음
            if cls in self.PEOPLE:
                if still < P.UTURN_PED_STILL_SEC:
                    out.append((o, f'유턴 자리의 {ko}', False))
            elif cls in self.VEHICLES:
                if still < P.UTURN_VEH_PARK_SEC:
                    out.append((o, f'유턴 자리에 막 선 {ko}', False))
            elif still < P.UTURN_UNKNOWN_STILL_SEC:
                out.append((o, '유턴 자리의 물체', False))
        return out

    def uturn_blockers(self, u):
        return [o for o, _, _ in self.uturn_judge(u, 0.0)]

    def uturn_gate(self, dt):
        P = self.P
        xy = self.pose_xy()
        if xy is None:
            return
        if self.uturn is None:
            for u in self.leg_uturns:
                if math.hypot(xy[0] - u["entry"][0], xy[1] - u["entry"][1]) < P.UTURN_APPROACH_M:
                    self.uturn = {"u": u, "status": "check", "clear_t": 0.0, "wait_t": 0.0,
                                  "commit_odo": None, "warned": False, "forced": False, "why": ""}
                    break
            if self.uturn is None:
                return
        g = self.uturn
        u = g["u"]
        d_entry = math.hypot(xy[0] - u["entry"][0], xy[1] - u["entry"][1])
        if g["commit_odo"] is None and d_entry < P.UTURN_COMMIT_M and not self.hold_on:
            g["commit_odo"] = self.B.odometer()
            g["status"] = "go"
        if g["commit_odo"] is not None:        # 돌고 있음 -> 다 돌면 끝
            if self.B.odometer() - g["commit_odo"] >= 0.8 * u["length_m"]:
                self.log_event('uturn_done', self.goal_key, uturn=u["name"], wait_s=round(g["wait_t"], 1),
                               forced=g["forced"])
                self.leg_uturns = [x for x in self.leg_uturns if x is not u]
                self.uturn = None
            return
        if d_entry > P.UTURN_APPROACH_M + 10.0:    # 다른 길로 빠짐 (경로 변경 등)
            self.uturn = None
            return
        judged = [] if g["forced"] else self.uturn_judge(u, dt)
        if self.hold_on and judged and g["wait_t"] >= P.UTURN_MAX_WAIT_SEC:
            if not any(m for _, _, m in judged):
                # 오래 기다렸는데 남은 건 서 있는 것뿐 -> 돈다 (대부분의 상황에서 돌기)
                g["forced"] = True
                judged = []
                self.warn(f'{self.uname(u)}: {P.UTURN_MAX_WAIT_SEC:.0f}초 기다렸고 남은 물체가 서 있어 돕니다.')
                self.log_event('uturn_force', self.goal_key, uturn=u["name"])
            elif not g["warned"]:
                g["warned"] = True
                self.alert = f'{self.uname(u)} 앞에서 {P.UTURN_MAX_WAIT_SEC:.0f}초째 대기 (움직이는 물체): 원격 확인 필요'
                self.warn(self.alert)
        g["seen_t"] = (g.get("seen_t", 0.0) + dt) if judged else 0.0   # [sungju 12/16o] debounce cluster flicker
        if judged and not self.hold_on and g["seen_t"] < getattr(P, "UTURN_SEEN_SEC", 0.5):
            judged = []
        if judged:
            g["clear_t"] = 0.0
            why = ', '.join(sorted({w for _, w, _ in judged}))
            if not self.hold_on:
                self.hold_on = True
                g["status"] = "wait"
                self.info(f'{self.uname(u)} 앞: {why}. 비킬 때까지 기다립니다.')
                self.log_event('uturn_hold', self.goal_key, uturn=u["name"], n=len(judged), why=why)
                self.spawn(lambda u=u: self.B.set_hold(True, reason=f'uturn:{u["name"]}'))
            g["why"] = why
        elif self.hold_on:
            g["clear_t"] += dt
            if g["clear_t"] >= P.UTURN_CLEAR_SEC or g["forced"]:
                self.hold_on = False
                self.hold_release_t = self.now()
                g["status"] = "check"
                if self.alert and self.uname(u) in self.alert:
                    self.alert = None
                if not g["forced"]:
                    self.info(f'{self.uname(u)} 자리가 비었습니다. 돕니다.')
                self.log_event('uturn_release', self.goal_key, uturn=u["name"], wait_s=round(g["wait_t"], 1))
                self.spawn(lambda: self.B.set_hold(False))
        if self.hold_on:
            g["wait_t"] += dt

    def uturns_on_leg(self, frm, leg_stops):
        segs = [frm] + list(leg_stops)
        return [u for u in self.R.uturns if u["after"] in segs]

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
            waited = self.now() - r["t"]
            why.append(f'탑승 요청 ({waited:.0f}초 기다림)')
            self.log_event('served_station', k, waited_s=round(waited, 1))
        return ', '.join(why)

    def end_leg(self, k):
        self.cur_key = k
        self.seg_from, self.vp_passed = k, set()
        self.in_leg = False
        self.leg_stops = []
        self.goal_key = None
        self.going_idle = False
        self.extend_failed = None
        self.leg_uturns, self.uturn = [], None
        self.stuck_t, self.stuck_stage, self.alert, self.free_t = 0.0, 0, None, 0.0

    def stop_error(self, k):
        xy = self.pose_xy()
        if xy is None:
            return None
        x, y = self.goal_xy(k)
        return round(math.hypot(x - xy[0], y - xy[1]), 3)

    def arrive_at(self, k):
        err = self.stop_error(k)
        if k == PARK:
            with self.lock:
                self.end_leg(self.P.IDLE_PARK["after"])
                self.at_park = True
                self.state = "IDLE"
                self.door_open = False
                self.idle_since = self.now()
            self.info(f'{self.kname(PARK)}에 도착, 문 닫고 대기합니다.')
            self.log_event('arrive', PARK, stop_err_m=err, door=False)
            return
        with self.lock:
            loop_end = (k == self.run_until and k not in self.requests and not self.bell)
            if loop_end:
                self.run_until = None
                self.end_leg(k)
        if loop_end:
            self.info(f'{self.kname(k)}까지 한 바퀴 돌았습니다. 눌린 버튼이 없어 운행을 쉽니다.')
            self.log_event('arrive', k, stop_err_m=err, door=False)
            self.jobs.put(self.job_next_leg)
            return
        with self.lock:
            info = self.serve_stop(k)
            if self.bell:
                self.bell = False
                info = '하차벨' + (', ' + info if info else '')
            was_idle = self.going_idle
            self.end_leg(k)
            quiet = info is None and was_idle
            if not quiet:
                if info is None:
                    info = '취소된 요청 (문만 열었다 닫음)'
                self.state = "DWELL"
                self.door_open = True
                self.dwell_key = k
                self.dwell_xy, self.dwell_xy_key = self.pose_xy(), k   # 실제로 선 자리 (다시 열기 판단 기준)
                self.dwell_info = info
                self.dwell_start = self.now()
                self.start_door_open()
        self.log_event('arrive', k, stop_err_m=err, door=not quiet)
        if quiet:
            self.info(f'{self.kname(k)} 도착 (요청 없음, 문 열지 않음)')
            self.jobs.put(self.job_next_leg)
            return
        self.info(f'{self.kname(k)} 정차, 문 열림: {info}. 문 열고 {self.P.DWELL_SEC:.0f}초 뒤 닫고 출발'
                  + (f' (정차 오차 {err:.2f} m)' if err is not None else ''))

    def finish_dwell(self):
        with self.lock:
            if self.state != "DWELL":
                return
            self.state = "STARTING"
            k = self.dwell_key
            self.dwell_key = None
            self.door_open = False
            self.door_phase = "closed"
            warn = self.boarded_at == k and not self.dest_since_board
            if warn:
                if self.P.NO_DEST_POLICY == "loop":
                    self.run_until = k
                else:
                    self.await_dest = True
                    self.await_since = self.last_remind = self.now()
            self.boarded_at = None
        self.info(f'{self.kname(k)} 문 닫힘')
        if warn and self.P.NO_DEST_POLICY == "loop":
            self.warn(f'{self.kname(k)}에서 탄 사람이 도착지를 안 눌렀습니다. 그때까지 한 바퀴 돕니다.')
        elif warn:
            self.warn(f'{self.kname(k)}에서 도착지가 안 눌렸습니다. 탄 사람은 내릴 정류장을 눌러 주세요.')
        self.jobs.put(self.job_next_leg)

    # ---------- 이동 작업 ----------
    def job_next_leg(self):
        ep = self.estop_epoch
        with self.lock:
            if self.aborted(ep):
                return
            frm = self.cur_key
            target = self.R.next_of(frm) if self.bell else self.next_target(frm)
            if target is None and self.run_until:
                target = self.run_until
            cruise = False
            if target is None and self.P.OPERATION == "circulate" and not self.await_dest:
                target, cruise = frm, True          # 호출이 없어도 한 바퀴 (지나가며 호출을 받음)
            if target is None:
                self.state = "IDLE"
                self.goal_key = None
                self.leg_stops = []
                self.idle_since = self.now()
                idle = True
            else:
                idle = False
                self.goal_key = target
                self.leg_stops = self.path_vias(frm, target)
                self.passed = set()
                self.change_failed = set()
                self.going_idle = cruise
        if idle:
            where = self.kname(PARK) if self.at_park else self.kname(frm)
            if self.await_dest:
                self.info(f'{where}에서 문을 닫고 도착지 버튼을 기다립니다.')
            else:
                self.info(f'눌린 버튼이 없어 {where}에서 대기합니다.')
            return
        if target == self.run_until and not self.has_work(target):
            self.info(f'도착지를 안 누른 사람이 있을 수 있어 {self.kname(target)}까지 한 바퀴 돕니다.')
        if cruise:
            self.info('순환 운행: 호출이 없어도 한 바퀴 돕니다.')
        self.start_leg(target, ep, self.job_next_leg)

    def job_go_idle(self, target):
        ep = self.estop_epoch
        with self.lock:
            if self.aborted(ep) or self.state != "STARTING":
                return
            go_work = bool(self.requests or self.bell)
            if not go_work:
                frm = self.cur_key
                self.goal_key = target
                self.leg_stops = self.path_vias(frm, target)
                self.passed = set()
                self.change_failed = set()
                self.going_idle = True
                self.await_dest = False
        if go_work:
            self.job_next_leg()
            return
        self.info(f'호출이 없어 {self.ro(self.kname(target))} 가서 기다립니다.')
        self.start_leg(target, ep, lambda: self.job_go_idle(target))

    def start_leg(self, target, ep, retry_job):
        with self.lock:
            frm = self.cur_key
            vias = list(self.leg_stops)
        ok = self.depart(target, vias, ep)
        with self.lock:
            if self.aborted(ep):
                self.retry_job = retry_job
                return
            if ok:
                self.in_leg = True
                self.at_park = False
                self.leg_start_odo = self.B.odometer()
                self.leg_uturns = self.uturns_on_leg(frm, vias) if target != PARK else []
                self.uturn = None
                self.hold_on = False
                self.stuck_t, self.stuck_stage, self.alert, self.free_t = 0.0, 0, None, 0.0
                self.state = "MOVING"
                self.log_event('depart', frm, goal=target, vias=vias)
                return
        self.halt(retry_job)

    def job_resume(self):
        """비상정지 해제 / 경로 사라짐 / 재전환 실패 뒤 주행 이어 가기"""
        ep = self.estop_epoch
        try:
            rs = self.B.route_state()
            if rs == "ARRIVED":
                with self.lock:
                    if not self.aborted(ep):
                        self.state = "MOVING"
                return
            if rs == "SET":
                ok = self.B.engage(lambda: self.aborted(ep))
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
        finally:
            self.recovering = False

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
                    segs = [self.cur_key] + self.leg_stops
                    self.leg_uturns = [u for u in self.leg_uturns if u["after"] in segs]
                if self.bell and not self.has_work(k):
                    self.info(f'하차벨: 다음 정류장 {self.kname(k)}에 섭니다.')
                else:
                    self.info(f'가는 길의 {self.kname(k)} 버튼이 눌려 먼저 섭니다.')
            else:
                with self.lock:
                    self.change_failed.add(k)
                self.warn(f'{self.ro(self.kname(k))} 목표를 바꾸지 못했습니다. 이번에는 지나가고 다음 바퀴에 들릅니다.')
        finally:
            self.changing = False

    def job_extend(self, new):
        try:
            with self.lock:
                old = self.goal_key
                if old is None or self.has_work(old) or self.bell:
                    return
                vias = [s for s in self.leg_stops if s not in self.passed] + [old] + self.path_vias(old, new)
            if self.change_route(new, vias):
                with self.lock:
                    self.goal_key = new
                    self.leg_stops = vias
                    self.passed = set()
                    self.going_idle = (new == PARK)
                    known = {u["name"] for u in self.leg_uturns}
                    self.leg_uturns += [u for u in self.uturns_on_leg(old, self.path_vias(old, new))
                                        if u["name"] not in known]
                self.info(f'{self.kname(old)} 요청이 취소되어 {self.kname(new)}까지 갑니다.')
            else:
                with self.lock:
                    self.extend_failed = old
                self.warn(f'목표를 바꾸지 못했습니다. {self.kname(old)}에 서서 문만 열었다 닫습니다.')
        finally:
            self.changing = False

    def make_way(self):
        """여러 대 운행: 승강장에서 놀고 있는데 다른 셔틀이 이 자리에 서야 함 -> 다음 정류장으로 비켜 줌"""
        with self.lock:
            if self.state != "IDLE" or self.at_park:
                return False
            self.state = "STARTING"
            nxt = self.R.next_of(self.cur_key)
        self.info(f'다른 셔틀이 이 정류장에 서야 해서 {self.ro(self.kname(nxt))} 비켜 줍니다.')
        self.log_event('make_way', self.cur_key)
        self.jobs.put(lambda: self.job_go_idle(nxt))
        return True

    def halt(self, retry_job, msg=None):
        ctl = self.B.control_state() or {}
        blocked = ctl.get("state") in ("HOLD", "EMERGENCY", "BRAKE")
        with self.lock:
            self.retry_job = retry_job
            if self.estop:
                return
            self.state = "HALTED"
            self.halt_by_safety = blocked            # 안전 감시가 앞 물체로 붙잡고 있어서 못 떠남 -> 풀리면 저절로 다시 시도
            self.halt_clear_t = None
        if blocked:
            self.error(f'출발하지 못해 멈췄습니다. 안전 감시가 정지를 유지하고 있습니다 ({ctl.get("reason", "")}). '
                       '앞을 막은 물체가 치워지면 저절로 다시 출발합니다.')
        else:
            self.error(msg or '출발하지 못해 멈췄습니다. Autoware 상태를 확인한 뒤 재시도(retry)하세요.')
        self.log_event('halt', self.cur_key, by_safety=blocked, ctl=ctl.get("reason"))

    def check_halt_clear(self, now):
        """안전 감시 때문에 멈춘 뒤, 감시가 3초 넘게 풀려 있으면 재시도"""
        if self.state != "HALTED" or not getattr(self, "halt_by_safety", False) or self.retry_job is None:
            return
        ctl = self.B.control_state() or {}
        if ctl.get("state") in ("HOLD", "EMERGENCY", "BRAKE"):
            self.halt_clear_t = None
            return
        if self.halt_clear_t is None:
            self.halt_clear_t = now
        elif now - self.halt_clear_t >= 3.0:
            self.halt_by_safety = False
            self.info('앞이 비어 다시 출발해 봅니다.')
            self.retry()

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
        self.info('다시 시도합니다.')
        self.jobs.put(job)

    # ---------- 백엔드 호출 ----------
    def depart(self, key, wps, ep):
        self.last_route_cmd = self.now()
        via_txt = ' -> '.join(self.kname(k) for k in wps) or '없음'
        self.info(f'경로 설정: 목표 {self.kname(key)}, 지나감 {via_txt}')
        ok, msg = self.B.depart(self.goal_tuple(key), self.route_points(key, wps),
                                lambda: self.aborted(ep))
        if not ok and not self.aborted(ep):
            self.error(f'{self.ro(self.kname(key))} 출발 실패: {msg}')
        if ok and self.aborted(ep):          # 전환 직전에 비상정지가 눌렸으면 다시 세운다
            self.send_stop()
            return False
        if ok:
            self.info('자율주행 모드 전환 성공, 이동 시작')
        return ok

    def route_cmd_ok(self):
        """경로 변경 간격 (ROUTE_CHANGE_MIN_SEC). 너무 붙으면 이번 틱은 건너뛰고 다음 틱에 다시 판단"""
        return self.now() - self.last_route_cmd >= self.P.ROUTE_CHANGE_MIN_SEC

    def change_route(self, key, wps):
        via_txt = ' -> '.join(self.kname(k) for k in wps) or '없음'
        self.last_route_cmd = self.now()
        self.info(f'경로 변경: 목표 {self.kname(key)}, 지나감 {via_txt}')
        ok, msg = self.B.change_route(self.goal_tuple(key), self.route_points(key, wps))
        if not ok:
            self.warn(f'경로 변경 실패: {msg}')
        return ok

    # ---------- 제어로 보내는 상태 (INTERFACE.md, /shuttle/judgement/state) ----------
    def judgement_state(self):
        s = self.snapshot(since=10 ** 9)
        g = s["goal"]
        goal = None
        if g:
            x, y, qz, qw = self.goal_tuple(g)
            goal = {"key": g, "name": s["goal_name"], "x": x, "y": y, "qz": qz, "qw": qw,
                    "dist_m": round(self.dist_goal(g), 1), "stop": not s["going_idle"],
                    "leg_m": round(max(self.B.odometer() - self.leg_start_odo, 0.0), 1) if self.in_leg else 0.0}
        onboard = bool(s["bell"] or s["await_dest"] or any(r["dest"] for r in s["requests"].values()))
        return {"state": s["state"], "door_open": s["door_open"], "goal": goal, "onboard_likely": onboard,
                "hold": s["hold"], "uturn": s["uturn"], "estop": s["state"] == "ESTOP",
                "operation": s["operation"], "route": s["route_id"], "alert": s["alert"]}

    # ---------- 화면용 ----------
    def last_key(self):
        if self.in_leg:
            for k in reversed(self.leg_stops):
                if k in self.passed:
                    return k
        return self.cur_key

    def snapshot(self, since=0):
        now = self.now()
        with self.lock:
            st = self.state
            p = self.B.pose()
            here = self.dwell_key if st == "DWELL" else (self.cur_key if st == "IDLE" and not self.at_park else None)
            ut = None
            if self.uturn:
                ut = {"name": self.uturn["u"]["name"], "status": self.uturn["status"],
                      "wait_s": round(self.uturn["wait_t"], 1), "why": self.uturn.get("why", "")}
            goal = self.goal_key
            return {
                "state": st, "state_ko": STATE_KO.get(st, st),
                "door_open": self.door_open, "door_held": self.button_held,
                "door_phase": self.door_phase if st == "DWELL" else ("open" if self.door_open else "closed"),
                "door_move_sec": self.P.DOOR_MOVE_SEC,
                "cur": self.cur_key, "here": here, "last": self.last_key(), "at_park": self.at_park,
                "goal": goal, "goal_name": self.kname(goal) if goal else None,
                "dwell_key": self.dwell_key,
                "dwell_left": round(max(0.0, self.dwell_until - now), 1) if st == "DWELL" else 0,
                "dwell_sec": self.P.DWELL_SEC,
                "await_dest": self.await_dest, "going_idle": self.going_idle, "run_until": self.run_until,
                "bell": self.bell,
                "requests": {k: {"station": r["station"], "dest": r["dest"], "age": round(now - r["t"])}
                             for k, r in self.requests.items()},
                "leg_stops": list(self.leg_stops), "passed": sorted(self.passed),
                "pose": {"x": p[0], "y": p[1], "yaw": p[2]} if p else None,
                "speed": round(self.B.speed(), 2),
                "autonomous": self.B.is_autonomous(),
                "estop_prev": self.estop_prev,
                "uturn": ut, "hold": self.hold_on, "alert": self.alert,
                "stop_why": self.stop_why if st == "MOVING" else None,
                "control": self.B.control_state(),
                "operation": self.P.OPERATION, "route_id": self.R.id,
                "msgs": [m for m in self.msgs if m["id"] > since],
                "eta": {k: round(self.eta_sec(k)) for k in self.R.order},
                "stops": [{"key": k, "name": self.R.name(k), "en": self.R.locations[k]["en"],
                           "x": self.R.locations[k]["goal"][0], "y": self.R.locations[k]["goal"][1],
                           "leg_m": self.R.leg_m[k]} for k in self.R.order],
            }

    def command(self, cmd, stop=None):
        """패널·터미널 버튼 -> 동작. 처리했으면 True"""
        stop = None if stop is None else str(stop)
        if cmd in ("call", "call_cancel", "dest", "dest_cancel") and stop not in self.R.locations:
            return False
        table = {
            "call": lambda: self.station_button(stop),
            "call_down": lambda: self.station_button(stop, direction="down"),
            "call_cancel": lambda: self.station_cancel(stop),
            "dest": lambda: self.dest_button(stop),
            "dest_cancel": lambda: self.dest_cancel(stop),
            "bell": self.bell_button,
            "open": lambda: self.door_open_button(held=False),
            "open_press": lambda: self.door_open_button(held=True),
            "open_release": self.button_release,
            "close": self.door_close_button,
            "estop": self.estop_press,
            "resume": self.estop_release,
            "retry": self.retry,
        }
        fn = table.get(cmd)
        if fn is None:
            return False
        fn()
        return True
