"""가짜 시뮬레이터 묶음: 노선 + 가짜 Autoware + 셔틀 판단 로직을 시뮬레이션 시간으로 돌린다."""
from .backend_mock import MockBackend, SimClock
from .core import Params, ShuttleCore
from .stops import Route


class Sim:
    TICK = 0.5            # 셔틀 노드 주기 (ROS 노드와 같음)

    def __init__(self, params=None, route=None, vehicle=None, dt=0.1, seed=0, quiet=True, control=False, **mock_kw):
        """control=True: 성주 안전 감시(통합판)를 같이 돌림. 접근 감속·탑승 속도·유턴 정지 요청이 제어 쪽 코드로 처리됨"""
        self.R = route or Route(vehicle=vehicle)
        self.clock = SimClock()
        self.P = params or Params()
        self.B = MockBackend(self.R, self.clock, start_key=self.P.INITIAL_KEY, seed=seed, **mock_kw)
        self.lines = []
        on_log = None if quiet else (lambda lv, tx: print(f'[{self.clock.stamp()}] {lv:5s} {tx}'))
        self.core = ShuttleCore(self.R, self.B, self.P, clock=self.clock, threaded=False,
                                on_log=lambda lv, tx: (self.lines.append((self.clock.now(), lv, tx)),
                                                       on_log and on_log(lv, tx)))
        self.dt = dt
        self._next_tick = 0.0
        self.ctrl = None
        if control:
            from .control_loop import SupervisorInLoop
            self.ctrl = SupervisorInLoop(judge_fn=self.core.judgement_state)
            self.B.ctrl = self.ctrl
            self.B.hold_via = "control"
            self.B.approach = None             # 접근 감속은 제어(policy_cap)가 함
        self.hooks = []       # 매 걸음 불리는 함수 (승객 모형 등)

    def step(self):
        self.clock.advance(self.dt)
        self.B.step(self.dt)
        for h in self.hooks:
            h(self)
        if self.clock.now() >= self._next_tick:
            self._next_tick += self.TICK
            self.core.tick()
        self.core.run_jobs()

    def run(self, seconds, until=None):
        """seconds 만큼 돌림. until(sim) 이 True 가 되면 일찍 멈추고 True 를 돌려준다"""
        end = self.clock.now() + seconds
        while self.clock.now() < end:
            self.step()
            if until is not None and until(self):
                return True
        return False

    # 편의
    def cmd(self, c, stop=None):
        ok = self.core.command(c, stop)
        self.core.run_jobs()
        return ok

    @property
    def state(self):
        return self.core.state

    def said(self, text):
        return any(text in tx for _, _, tx in self.lines)
