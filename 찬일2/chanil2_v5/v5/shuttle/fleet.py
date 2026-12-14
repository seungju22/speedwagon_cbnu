"""셔틀 여러 대 (가짜 시뮬레이터). 차마다 판단 로직(ShuttleCore)은 그대로 하나씩 돌고,
여기서는 차들 사이의 일만 한다.

  mode="single"   : 1대, 정방향
  mode="same"     : 2대, 둘 다 정방향 (반 바퀴 떨어져 출발). 호출은 도착 예상이 빠른 차에 맡김
  mode="opposite" : 2대, A 정방향 / B 반대 방향. 정류장 호출 ▲ = A, ▼ = B (엘리베이터처럼 방향 버튼)

차들 사이의 일
  - 다른 셔틀을 "움직이는 차" 물체로 넣어 줌 -> 유턴 판단이 맞은편 셔틀을 기다림
  - 같은 승강장 양보: 내 목표 정류장에 다른 셔틀이 서 있으면 30 m 앞에서 기다림
    (개성재·도서관 북문은 승강장이 한 곳이라 두 방향 셔틀이 같은 자리에 섬)
  - same 모드: 한 차가 정류장에서 사람을 다 태우면 다른 차의 같은 정류장 호출을 지움
"""
import copy
import math

from .backend_mock import MockBackend, SimClock
from .core import Params, ShuttleCore
from .stops import Route

SHARED_YIELD_M = 30.0      # 목표 정류장까지 이 안이면 다른 셔틀이 서 있는지 봄
SHARED_OCCUPIED_M = 12.0   # 다른 셔틀이 목표점 이 안에 서 있으면 "자리 있음"


class Vehicle:
    def __init__(self, name, direction, route, backend, core):
        self.name, self.direction, self.R, self.B, self.core = name, direction, route, backend, core


class FleetSim:
    TICK = 0.5

    def __init__(self, mode="opposite", params=None, vehicle="sprinter", dt=0.1, seed=0, quiet=True):
        self.mode = mode
        self.clock = SimClock()
        self.dt = dt
        self.lines = []
        base = params or Params(IDLE_MODE="stay")
        fwd = Route(vehicle=vehicle)
        specs = [("A", "up", fwd, "1")]
        if mode == "same":
            half = min(fwd.order, key=lambda k: abs(fwd.cum_m[k] - fwd.loop_m / 2))
            specs.append(("B", "up", fwd, half))
        elif mode == "opposite":
            specs.append(("B", "down", Route(vehicle=vehicle, reverse=True), "1"))
        self.vehicles = []
        for i, (name, d, route, start) in enumerate(specs):
            P = copy.copy(base)
            P.INITIAL_KEY = start
            B = MockBackend(route, self.clock, start_key=start, seed=seed * 10 + i)

            def on_log(lv, tx, name=name):
                self.lines.append((self.clock.now(), name, lv, tx))
                if not quiet:
                    print(f'[{self.clock.stamp()}] {name} {lv:5s} {tx}')
            core = ShuttleCore(route, B, P, clock=self.clock, threaded=False, on_log=on_log)
            self.vehicles.append(Vehicle(name, d, route, B, core))
        self.by_name = {v.name: v for v in self.vehicles}
        self._next_tick = 0.0
        self.hooks = []

    # ---------- 호출 배정 ----------
    def call(self, stop, direction=None):
        """정류장 호출. 맡은 차 이름을 돌려준다"""
        if self.mode == "opposite":
            v = self.by_name["B" if direction == "down" else "A"]
        elif self.mode == "same":
            lit = [v for v in self.vehicles if (v.core.requests.get(stop) or {}).get("station")]
            v = lit[0] if lit else min(self.vehicles, key=lambda v: v.core.eta_sec(stop))
        else:
            v = self.vehicles[0]
        v.core.station_button(stop)
        return v.name

    # ---------- 차들 사이 ----------
    def coordinate(self):
        poses = {}
        for v in self.vehicles:
            p = v.B.pose()
            spd = v.B.speed()
            poses[v.name] = p
            v._obj = {"id": "shuttle_" + v.name, "cls": "bus", "x": p[0], "y": p[1], "speed": spd,
                      "vx": spd * math.cos(math.radians(p[2])), "vy": spd * math.sin(math.radians(p[2]))}
        for v in self.vehicles:
            others = [o for o in self.vehicles if o is not v]
            v.B.extra_objects = [o._obj for o in others]
            hold = False
            g = v.core.goal_key
            if g and v.core.state == "MOVING" and g in v.R.locations:
                gx, gy = v.core.goal_xy(g)
                p = poses[v.name]
                if math.hypot(p[0] - gx, p[1] - gy) < SHARED_YIELD_M:
                    for o in others:
                        q = poses[o.name]
                        if math.hypot(q[0] - gx, q[1] - gy) < SHARED_OCCUPIED_M and o.B.speed() < 0.3:
                            hold = True
                            if o.core.state == "IDLE":
                                o.core.make_way()      # 할 일 없이 자리만 차지 -> 비켜 달라고 함
            if hold and not v.B.ext_hold:
                v.core.info('다음 정류장에 다른 셔틀이 서 있어 비킬 때까지 기다립니다.')
                v.core.log_event('platform_yield', g)
            v.B.ext_hold = hold
            v.core.ext_wait = hold

    def step(self):
        self.clock.advance(self.dt)
        for v in self.vehicles:
            v.B.step(self.dt)
        self.coordinate()
        for h in self.hooks:
            h(self)
        if self.clock.now() >= self._next_tick:
            self._next_tick += self.TICK
            for v in self.vehicles:
                v.core.tick()
        for v in self.vehicles:
            v.core.run_jobs()

    def run(self, seconds, until=None):
        end = self.clock.now() + seconds
        while self.clock.now() < end:
            self.step()
            if until is not None and until(self):
                return True
        return False
