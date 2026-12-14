"""판단(찬일2/v5) + 제어(성주 안전 감시 통합판) 를 가짜 시뮬레이터에서 같이 돌리는 시험.

    cd 찬일2/v5 && python3 -m pytest -q tests/test_integration.py
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from shuttle.core import Params            # noqa: E402
from shuttle.sim import Sim                # noqa: E402
from shuttle.control_loop import sv        # noqa: E402


def mk(**kw):
    return Sim(Params(IDLE_MODE="stay", **kw), control=True)


def dwell(s, k, limit=1500):
    return s.run(limit, until=lambda s: s.core.state == "DWELL" and s.core.dwell_key == k)


def ev(s, name):
    return [e for e in s.core.log if e["event"] == name]


def ahead_xy(s, d):
    """차 앞 d m 의 경로 위 점"""
    x, y, _ = s.B.xy_at(s.B.s_now() + d)
    return x, y


# ---------- 순수 함수 ----------
def test_policy_cap_rules():
    P = sv.POLICY
    ego = (0.0, 0.0, 0.0, 3.0)
    assert sv.policy_cap(None, ego, 10, 0)[0] == P["cruise_kmh"]
    j = {"state": "MOVING", "onboard_likely": True,
         "goal": {"x": 100.0, "y": 0.0, "qz": 0.0, "qw": 1.0, "leg_m": 200.0}}
    assert sv.policy_cap(j, ego, 0, 0)[0] == P["passenger_kmh"]
    assert sv.policy_cap(j, (80.0, 0.0, 0.0, 3.0), 0, 0)[0] == P["approach_kmh"]
    assert sv.policy_cap(j, (98.5, 0.0, 0.0, 1.0), 0, 0)[0] == P["creep_kmh"]
    assert sv.policy_cap(j, (80.0, 0.0, math.pi, 3.0), 0, 0)[0] == P["passenger_kmh"]   # 맞은편 차로
    j["goal"]["leg_m"] = 10.0                                                             # 막 출발
    assert sv.policy_cap(j, (99.0, 0.0, 0.0, 1.0), 0, 0)[0] == P["passenger_kmh"]
    assert sv.policy_cap(j, ego, 10, 0)[0] == P["cruise_kmh"]                             # 판단 상태 끊김


def test_judge_hold_latches_after_stop():
    h = sv.JudgeHold()
    assert h.cap(3.0) == (None, False)
    h.set(True, "uturn:library_corner")
    assert h.cap(3.0) == (0.0, False)          # 아직 달리는 중: 속도 0 으로 줄이기만
    assert h.cap(0.2) == (0.0, True)           # 서면 게이트로 붙잡음 (기어가기 방지)
    h.set(False)
    assert h.cap(0.0) == (None, False)


def test_sprinter_front_offset():
    assert abs(sv.CFG["front_offset"] - (3.661 + 1.015)) < 1e-6
    assert len(sv.load_route_stops()) == 6


# ---------- 판단 + 제어 같이 ----------
def test_ride_with_control_slows_near_stop_not_for_passenger():
    s = mk()
    s.cmd("call", "2")
    assert dwell(s, "2")
    assert any("정류장 접근" in r[3] for r in s.ctrl.log)
    s.cmd("dest", "3")                         # 사람이 타도 15 km/h (12/14 결정)
    vmax = 0.0
    while not (s.core.state == "DWELL" and s.core.dwell_key == "3"):
        s.step()
        vmax = max(vmax, s.B.speed())
        assert s.clock.now() < 2000
    assert 14 / 3.6 < vmax <= 15 / 3.6 + 0.05
    assert not [e for e in s.core.log if e["event"].startswith("watchdog")]


def test_pedestrian_in_lane_safety_stops_and_judge_waits():
    s = mk()
    s.cmd("call", "3")
    s.run(80)
    x, y = ahead_xy(s, 25.0)
    t = s.clock.now()
    s.B.scripted_objects.append({"id": "ped", "cls": "pedestrian", "x": x, "y": y, "t0": t, "t1": t + 60})
    s.run(30)
    assert s.B.speed() < 0.05 and s.ctrl.state["state"] in ("HOLD", "EMERGENCY", "BRAKE")
    assert s.B.is_autonomous()                                  # 정지 모드로 바꾸지 않음
    gap = math.dist(s.B.pose()[:2], (x, y))
    assert gap > sv.CFG["front_offset"] + 1.0                   # 사람 앞에서 섬
    assert ev(s, "stop_reason") and not ev(s, "watchdog_stuck")  # 판단은 막힘으로 안 봄 (경로 다시 안 걸음)
    s.run(40)                                                   # 사람이 비킴
    assert dwell(s, "3")


def test_uturn_hold_goes_through_control():
    s = mk()
    s.cmd("call", "5")
    assert dwell(s, "5", limit=2500)
    s.cmd("dest", "6")
    u = next(u for u in s.R.uturns if u["name"] == "library_corner")
    for _ in range(3000):
        if math.dist(s.B.pose()[:2], u["entry"]) <= 32:
            break
        s.step()
    t = s.clock.now()
    s.B.scripted_objects.append({"id": "car", "cls": "car", "x": u["mid"][0] + 20, "y": u["mid"][1],
                                 "vx": -3.0, "vy": 0.0, "t0": t, "t1": t + 20})
    s.run(7)
    assert s.core.hold_on and s.ctrl.jhold.on
    assert s.B.speed() < 0.05 and s.B.is_autonomous()          # 자율주행 유지한 채 섬
    assert s.ctrl.state["state"] == "HOLD" and "판단 요청" in s.ctrl.state["reason"]
    assert dwell(s, "6")
    assert not s.ctrl.jhold.on
