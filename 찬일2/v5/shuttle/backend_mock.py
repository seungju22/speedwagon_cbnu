"""가짜 Autoware (CARLA·Autoware 없이 셔틀 판단 로직을 시험).

노선을 한 줄(순환 거리 s)로 펴서 차를 움직인다. 지도 좌표는 정류장 목표점과 유턴 점을 잇는 꺾은선을
구간 길이(노선 파일 length_m)에 맞게 늘려서 만든다 -> 지나침 판정·유턴 판단이 실제 좌표로 돈다.

흉내 내는 것
  - 경로 설정 / 경로 변경 / 도착(ARRIVED) / 자율주행 전환 / 정지 모드
  - 가속·감속(사다리꼴), 출발 지연(경로 설정 + 전환에 걸리는 시간)
  - 일부러 넣는 고장: 출발 실패, 경로 변경 실패, 정류장 아닌 곳에서 멈춤, 자율주행 풀림, 경로 사라짐
  - 물체: 정해진 시간에 정해진 자리에 나타나는 물체 (유턴 판단 시험)
흉내 내지 않는 것: 차선·조향·차 크기, 인지 오차, 다른 차와의 상호작용 -> CARLA 에서 봐야 함
"""
import math
import random


class SimClock:
    def __init__(self, start_hms=(8, 0, 0)):
        self.t = 0.0
        self.base = start_hms[0] * 3600 + start_hms[1] * 60 + start_hms[2]

    def now(self):
        return self.t

    def advance(self, dt):
        self.t += dt

    def stamp(self):
        s = int(self.base + self.t) % 86400
        return f'{s // 3600:02d}:{s // 60 % 60:02d}:{s % 60:02d}'


class MockBackend:
    def __init__(self, route, clock, start_key="1", v_max=4.2, accel=1.0, decel=1.0,
                 start_delay=2.0, stop_noise_m=0.0, park_offset_m=20.0, seed=0,
                 approach=((30.0, 8 / 3.6), (3.0, 2 / 3.6))):
        self.R = route
        self.clock = clock
        self.v_max, self.accel, self.decel = v_max, accel, decel
        self.start_delay = start_delay
        self.approach = approach              # 제어(성주) 속도 정책: 정류장 30 m 전부터 8 km/h, 3 m 전부터 2 km/h
        self.stop_noise_m = stop_noise_m
        self.park_offset_m = park_offset_m
        self.rng = random.Random(seed)
        self.log = lambda level, text: None

        self._build_path()
        self.odo = 0.0                       # 달린 거리 (끝없이 늘어남)
        self.s0 = route.cum_m[start_key]     # odo = 0 일 때 순환 위치
        self.v = 0.0
        self.rs = "UNSET"                    # UNSET / SET / ARRIVED
        self.auto = False
        self.hold = False
        self.goal_odo = None
        self.go_at = 0.0                     # 이 시각 전에는 출발 안 함 (출발 지연)
        # 고장 넣기
        self.fail_depart = 0                 # 앞으로 n 번 출발 실패
        self.fail_change = 0
        self.stuck_windows = []              # [(t0, t1)] 이 시간 동안 차가 못 감 (앞 막힘 등)
        self.disengage_at = []               # [t] 이 시각에 자율주행이 풀림
        self.short_stop_m = 0.0              # 목표 이만큼 앞에서 서고 ARRIVED 가 안 옴 (규민 handoff 의 4.5~6 m 앞 정지)
        self.planner_dead = []               # [(t0, t1)] 경로 계획 출력이 끊김. 끊겨도 차는 마지막 경로로 계속 감(나쁜 경우), 살아나면 경로 사라짐
        self._planner_was_dead = False
        self.route_lost_at = []              # [t] 이 시각에 경로가 사라짐
        self.scripted_objects = []           # objects() 설명 참고
        self.extra_objects = []              # 2대 운행: 다른 셔틀 (fleet.py 가 채움)
        self.lead_objects = []               # 노선을 따라 같은 방향으로 가는 물체 {"s0","v","t0","t1","cls","id"} (킥보드 등)
        self.ext_hold = False                # 2대 운행: 같은 승강장 양보 (fleet.py 가 켬)
        self.calls = []                      # 받은 명령 기록 (시험용)
        self.control = None                  # 가짜 제어 상태 {"state": "HOLD", "reason": "보행자"} (성주 safety_supervisor 흉내)
        self.factors = []                    # 가짜 Autoware 정지 이유 ["crosswalk"]
        self.hold_via = "stop"               # set_hold 방법: "stop"(정지 모드) / "control"(제어에 정지 요청)
        self.ctrl = None                     # 성주 안전 감시를 같이 돌릴 때 (control_loop.SupervisorInLoop)

    # ---------- 경로 모양 ----------
    def _build_path(self):
        R = self.R
        self.segs = []          # [(s_start, s_end, [(x, y)...], [누적 길이 비율...])]
        for k in R.order:
            nxt = R.next_of(k)
            pts = [R.locations[k]["goal"][:2]]
            pts += [v[:2] for v in getattr(R, "seg_vias", {}).get(k, [])]     # 구간 경유점
            for u in R.uturns:
                if u["after"] == k:
                    pts += [u["entry"], u["mid"], u["exit"]]
            pts.append(R.locations[nxt]["goal"][:2])
            lens = [math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1)]
            tot = sum(lens) or 1.0
            cum = [0.0]
            for L in lens:
                cum.append(cum[-1] + L / tot)
            s_a = R.cum_m[k]
            self.segs.append((s_a, s_a + R.leg_m[k], pts, cum))

    def xy_at(self, s):
        s %= self.R.loop_m
        for a, b, pts, cum in self.segs:
            if a <= s < b or (b >= self.R.loop_m and s >= a):
                f = (s - a) / (b - a)
                for i in range(len(pts) - 1):
                    if f <= cum[i + 1] or i == len(pts) - 2:
                        span = (cum[i + 1] - cum[i]) or 1.0
                        g = min(max((f - cum[i]) / span, 0.0), 1.0)
                        (x0, y0), (x1, y1) = pts[i], pts[i + 1]
                        yaw = math.degrees(math.atan2(y1 - y0, x1 - x0))
                        return x0 + (x1 - x0) * g, y0 + (y1 - y0) * g, yaw
        x, y = self.R.locations[self.R.order[0]]["goal"][:2]
        return x, y, 0.0

    def s_now(self):
        return self.s0 + self.odo

    def _goal_s(self, goal):
        """목표 자세 -> 순환 위치. 정류장 목표가 아니면 가장 가까운 정류장 뒤 park_offset_m (대기 칸)"""
        best, bd = None, 1e18
        for k in self.R.order:
            x, y = self.R.locations[k]["goal"][:2]
            d = math.hypot(x - goal[0], y - goal[1])
            if d < bd:
                best, bd = k, d
        s = self.R.cum_m[best]
        return s if bd < 0.5 else s + self.park_offset_m

    def _forward(self, s_goal, full_if_here):
        d = (s_goal - self.s_now()) % self.R.loop_m
        if d < 1.0 and full_if_here:
            d += self.R.loop_m
        return d

    # ---------- 백엔드 인터페이스 ----------
    def route_state(self):
        return self.rs

    def is_autonomous(self):
        return self.auto

    def speed(self):
        return self.v

    def pose(self):
        return self.xy_at(self.s_now())

    def odometer(self):
        return self.odo

    def objects(self):
        """scripted_objects: {"x","y","t0","t1", "cls"(기본 unknown), "id", "speed" 또는 "vx","vy"(m/s, 이때는 움직임)}
        + extra_objects (2대 운행에서 다른 셔틀)"""
        t = self.clock.now()
        out = []
        for i, o in enumerate(self.scripted_objects):
            if not (o.get("t0", 0) <= t < o.get("t1", 1e18)):
                continue
            q = {"id": o.get("id", f"obj{i}"), "cls": o.get("cls", "unknown"), "x": o["x"], "y": o["y"],
                 "speed": o.get("speed", 0.0)}
            if "vx" in o:
                dt_ = t - o.get("t0", 0)
                q.update(x=o["x"] + o["vx"] * dt_, y=o["y"] + o["vy"] * dt_, vx=o["vx"], vy=o["vy"],
                         speed=math.hypot(o["vx"], o["vy"]))
            out.append(q)
        for o in self.lead_objects:
            if not (o["t0"] <= t < o["t1"]):
                continue
            ts = min(t, o.get("stop_t", 1e18))          # stop_t 뒤로는 그 자리에 섬 (갑자기 서는 앞 물체 시험)
            v = o["v"] if t < o.get("stop_t", 1e18) else 0.0
            x, y, yaw = self.xy_at(o["s0"] + o["v"] * (ts - o["t0"]))
            r = math.radians(yaw)
            out.append({"id": o["id"], "cls": o["cls"], "x": x, "y": y, "vx": v * math.cos(r),
                        "vy": v * math.sin(r), "speed": v})
        return out + list(self.extra_objects)

    def control_state(self):
        if self.ctrl is not None:
            return self.ctrl.state
        return self.control

    def stop_factors(self):
        return list(self.factors) if self.v < 0.2 else []

    def depart(self, goal, vias, aborted):
        self.calls.append(("depart", goal, len(vias)))
        self.last_vias = list(vias)
        if self.fail_depart > 0:
            self.fail_depart -= 1
            return False, '경로 설정 실패 (가짜 고장)'
        if aborted():
            return False, '비상정지로 중단'
        if self.v > 0.05:
            return False, '차가 움직이는 중'
        d = self._forward(self._goal_s(goal), full_if_here=True)
        self.goal_odo = self.odo + d + (self.rng.gauss(0, self.stop_noise_m) if self.stop_noise_m else 0.0)
        self.rs, self.auto, self.hold = "SET", True, False
        self.go_at = self.clock.now() + self.start_delay
        return True, ''

    def change_route(self, goal, vias):
        self.calls.append(("change", goal, len(vias)))
        self.last_vias = list(vias)
        if self.fail_change > 0:
            self.fail_change -= 1
            return False, '경로 변경 실패 (가짜 고장)'
        if self.rs not in ("SET", "ARRIVED"):
            return False, '경로가 없음'
        d = self._forward(self._goal_s(goal), full_if_here=False)
        need = self.v * self.v / (2 * self.decel)
        if d < need:                      # 못 섬 -> Autoware 도 거부하거나 한 바퀴 돎. 여기선 거부
            return False, '너무 가까움'
        self.goal_odo = self.odo + d
        self.rs = "SET"
        return True, ''

    def engage(self, aborted):
        self.calls.append(("engage",))
        if aborted():
            return False
        if self.rs == "UNSET":
            return False
        self.auto = True
        return True

    def planner_age(self):
        t = self.clock.now()
        for a, b in self.planner_dead:
            if a <= t < b:
                return t - a
        return 0.0

    def stop(self):
        self.calls.append(("stop",))
        self.auto = False
        return True

    def set_hold(self, on, reason=""):
        """stop: 정지 모드로 세움 (자율주행이 풀림) / control: 제어에 속도 0 요청 (자율주행 유지)"""
        self.calls.append(("hold", on, self.hold_via))
        self.hold = on
        if not on and self.hold_via == "stop":
            self.auto = True
        if self.hold_via == "control":
            if self.ctrl is not None:
                self.ctrl.jhold.set(on, reason)
            else:
                self.control = {"state": "HOLD", "reason": "판단 요청"} if on else None
        return True

    # ---------- 한 걸음 ----------
    def step(self, dt):
        t = self.clock.now()
        for ta in list(self.disengage_at):
            if t >= ta:
                self.disengage_at.remove(ta)
                self.auto = False
        for ta in list(self.route_lost_at):
            if t >= ta:
                self.route_lost_at.remove(ta)
                self.rs, self.goal_odo = "UNSET", None
        dead = any(a <= t < b for a, b in self.planner_dead)
        if self._planner_was_dead and not dead:            # 컨테이너를 다시 띄움 -> 경로 없음
            self.rs, self.goal_odo, self.auto = "UNSET", None, False
        self._planner_was_dead = dead
        stuck = any(a <= t < b for a, b in self.stuck_windows) or bool(self.factors) or (
            self.control is not None and self.control.get("state") in ("HOLD", "EMERGENCY") and not self.hold)
        if self.ctrl is not None:          # 성주 안전 감시: 앞 경로(목표까지, 최대 80 m)와 물체로 제한 계산
            s_ = self.s_now()
            x, y, yaw = self.xy_at(s_)
            ahead = 80.0 if self.goal_odo is None else max(min(self.goal_odo - self.odo, 80.0), 0.0)
            pts = [self.xy_at(s_ + k)[:2] for k in range(0, int(ahead) + 1, 2)] + [self.xy_at(s_ + ahead)[:2]]
            ctrl_cap = self.ctrl.step(t, (x, y, math.radians(yaw), self.v), pts if ahead > 0.5 else [], self.objects())
            if ctrl_cap <= 0.0 and self.v < 0.05:
                stuck = True
        else:
            ctrl_cap = 1e9
        moving_ok = (self.auto and not self.hold and not self.ext_hold and self.rs == "SET" and self.goal_odo is not None
                     and t >= self.go_at and not stuck)
        if moving_ok:
            rem = self.goal_odo - self.odo - self.short_stop_m
            if rem <= 0.02 and self.v < 0.3:
                self.v = 0.0
                if not self.short_stop_m:
                    self.rs = "ARRIVED"
                return
            v_stop = math.sqrt(max(2 * self.decel * max(rem, 0.0), 0.0))
            target = min(self.v_max, v_stop)
            target = min(target, ctrl_cap)
            for dist, cap in self.approach or ():
                # 접근 구간 상한 + 그 상한까지 미리 줄이기
                ahead = max(rem - dist, 0.0)
                target = min(target, math.sqrt(cap * cap + 2 * self.decel * ahead))
            if target > self.v:
                self.v = min(target, self.v + self.accel * dt)
            else:
                self.v = max(target, self.v - self.decel * 1.5 * dt)
            if rem < 0.3:
                self.v = min(self.v, 0.3)
            if rem > 0.3 and self.v < 0.15 and target >= 0.15:
                self.v = max(self.v, min(target, 0.15))
            adv = min(self.v * dt, max(rem, 0.0))
            self.odo += adv
        else:
            brake = 4.0 if stuck else 1.5
            self.v = max(0.0, self.v - brake * dt)
            self.odo += self.v * dt
