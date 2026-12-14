"""가짜 시뮬레이터 안에서 성주 안전 감시(통합판 control/safety_supervisor.py)를 그대로 돌린다.

ROS 노드(SupervisorNode)가 10 Hz 로 하는 일 중 판단과 관계있는 것만 같은 순서로 흉내 냄:
  안전 감시 단계·제한(Supervisor.step) + 운행 속도 정책(policy_cap) + 판단 정지 요청(JudgeHold)
  -> 가장 낮은 제한, 정지 유지(HOLD)·게이트 비상정지, 판단에 보낼 상태(safety_state)
그래서 판단(core) 과 제어가 서로 기대하는 대로 움직이는지 CARLA 없이 시험할 수 있다.
"""
import importlib.util
import math
import os

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_spec = importlib.util.spec_from_file_location("safety_supervisor", os.path.join(HERE, "control", "safety_supervisor.py"))
sv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sv)

SIZE = {"pedestrian": (0.3, 0.3), "bicycle": (0.9, 0.3), "car": (2.3, 0.9), "bus": (3.0, 1.0),
        "truck": (3.5, 1.2), "unknown": (0.4, 0.4)}


class SupervisorInLoop:
    PERIOD = 0.1

    def __init__(self, judge_fn=None, stops=None, enabled=True):
        self.sup = sv.Supervisor(stops=stops or sv.load_route_stops() or {})
        self.jhold = sv.JudgeHold()
        self.judge_fn = judge_fn            # () -> /shuttle/judgement/state 와 같은 dict
        self.enabled = enabled
        self.hold = False                   # 안전 감시 정지 유지
        self.gate = False                   # 게이트 비상정지
        self.cap_mps = 1e9
        self.state = {"state": "CRUISE", "reason": ""}
        self.policy_why = ""
        self._t = -1e9
        self.log = []                       # (t, 단계, 제한 km/h, 이유)

    def objs(self, objects):
        out = []
        for o in objects:
            hl, wd = SIZE.get(o.get("cls", "unknown"), SIZE["unknown"])
            vx, vy = o.get("vx", 0.0), o.get("vy", 0.0)
            yaw = math.atan2(vy, vx) if math.hypot(vx, vy) > 0.1 else 0.0
            out.append(sv.Obj(id=str(o.get("id")), x=o["x"], y=o["y"], vx=vx, vy=vy, r=max(hl, wd),
                              cls=o.get("cls", "unknown"), yaw=yaw, hl=hl, wd=wd))
        return out

    def step(self, now, ego, path_pts, objects):
        """ego = (x, y, yaw, v). 0.1 초마다 다시 계산하고 그 사이엔 앞 결과 유지"""
        if now - self._t < self.PERIOD:
            return self.cap_mps
        self._t = now
        path = sv.Path(path_pts) if len(path_pts) >= 2 else None
        d = self.sup.step(now, ego, path, self.objs(objects))
        judge = self.judge_fn() if self.judge_fn else None
        pol_kmh, self.policy_why = sv.policy_cap(judge, ego, now, now)
        jh_kmh, jh_gate = self.jhold.cap(ego[3])
        safety_kmh = d.cap * 3.6 if self.enabled else 1e9
        cap_kmh = min(safety_kmh, pol_kmh, 1e9 if jh_kmh is None else jh_kmh)
        c = self.sup.c
        if self.enabled and d.tier >= 2 and d.gap <= c["standoff"] + 1.5 and ego[3] < 1.5 and not self.hold:
            self.hold = True
        if self.hold and (d.tier < 1 or d.gap > c["standoff"] + 4.0):
            self.hold = False
        self.gate = (self.enabled and ((d.hard and ego[3] > 0.3) or self.hold)) or jh_gate
        self.cap_mps = 0.0 if self.gate else cap_kmh / 3.6
        self.state = sv.safety_state(d, self.hold, self.jhold, self.enabled)
        self.log.append((round(now, 1), self.state["state"], round(cap_kmh, 1), self.state["reason"] or self.policy_why))
        return self.cap_mps
