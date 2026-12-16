import pytest
"""셔틀 판단 로직 시나리오 시험 (CARLA·Autoware 없이 가짜 시뮬레이터로).

    cd 찬일2/v5 && python3 -m pytest -q tests
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from shuttle.core import Params            # noqa: E402
from shuttle.sim import Sim                # noqa: E402
from shuttle.stops import Route            # noqa: E402


def mk(**kw):
    kw.setdefault("IDLE_MODE", "stay")
    return Sim(Params(**kw))


def until_dwell(s, key, limit=1500):
    return s.run(limit, until=lambda s: s.state == "DWELL" and s.core.dwell_key == key)


def events(s, name):
    return [e for e in s.core.log if e["event"] == name]


# ---------- 기본 운행 ----------
def test_route_files_load():
    v = Route(vehicle="sprinter")                     # 동결 판 v3.3zb + 승강장 v33k
    assert v.order == ["1", "2", "3", "4", "5", "6"]
    assert abs(v.loop_m - 3430.5) < 0.2
    assert {u["name"] for u in v.uturns} == {"library_corner"}       # 후문 섬 유턴은 막힘(s88)
    assert {u["after"] for u in v.uturns} == {"5"}
    assert v.seg_vias == {"2": [(634.741, 495.715, 53.95)]}           # 양성재 -> 후문 T자 삼거리 경유점
    with pytest.raises(ValueError):
        Route(vehicle="prius")                        # 동결 판엔 프리우스 노선 없음


def test_old_map_still_loads():
    from shuttle import stops
    m = stops.MAPS["v33d"]
    p = Route(path=m["route"]["prius"], uturn_path=m["uturns"])
    assert abs(p.loop_m - 3406.1) < 0.2
    assert {u["name"] for u in p.uturns} == {"back_gate_island", "library_corner"}
    assert p.seg_vias == {}


def test_segment_via_point_sent_and_dropped_after_pass():
    s = mk()
    s.cmd("call", "3")                                # 정문 -> 양성재 -> (T자 삼거리) -> 후문
    s.run(3)
    vp = (634.741, 495.715, 53.95)
    assert vp in s.B.last_vias
    assert s.B.last_vias.index(vp) > s.B.last_vias.index(s.R.locations["2"]["via"])   # 양성재 다음
    for _ in range(6000):
        s.step()
        if ("2", 0) in s.core.vp_passed:
            break
    assert events(s, "pass_via_point")
    s.B.route_lost_at.append(s.clock.now())           # 경로가 사라져 다시 넣을 때
    s.run(10)
    assert events(s, "watchdog_route_lost")
    assert vp not in s.B.last_vias                    # 이미 지난 경유점은 다시 안 넣음 (넣으면 되돌아감)
    assert until_dwell(s, "3")


def test_call_then_dest():
    s = mk()
    s.cmd("call", "3")
    assert until_dwell(s, "3")
    assert events(s, "served_station")[0]["stop"] == "3"
    s.cmd("dest", "5")
    assert until_dwell(s, "5")
    s.run(30)
    assert s.state == "IDLE" and s.core.cur_key == "5"
    assert all(e["stop_err_m"] < 0.5 for e in events(s, "arrive"))


def test_pick_up_on_the_way():
    """5번으로 가는 중에 3번 호출 -> 3번에 먼저 선다"""
    s = mk()
    s.cmd("call", "5")
    s.run(20)
    s.cmd("call", "3")
    assert until_dwell(s, "3")
    assert "5" in s.core.requests
    assert until_dwell(s, "5")


def test_just_passed_stop_waits_next_lap():
    s = mk()
    s.cmd("call", "4")
    s.run(1500, until=lambda s: "2" in s.core.passed)
    s.cmd("call", "2")                      # 방금 지나친 정류장
    assert until_dwell(s, "4")
    assert "2" in s.core.requests          # 아직 안 태움
    s.run(5 + 2 * s.core.P.DOOR_MOVE_SEC)  # 문 열림·닫힘 시간 (12/16)
    assert s.core.goal_key == "2" and s.core.leg_stops == ["5", "6", "1"]
    assert until_dwell(s, "2")


def test_cancel_far_goal_extends_to_next_work():
    s = mk()
    s.cmd("call", "3")
    s.cmd("call", "5")
    s.run(30)
    s.cmd("call_cancel", "3")
    s.run(5)
    assert s.core.goal_key == "5"
    assert until_dwell(s, "5")
    assert not events(s, "served_station")[0]["stop"] == "3"


def test_cancel_near_goal_stops_and_opens_once():
    s = mk()
    s.cmd("call", "2")
    s.run(600, until=lambda s: s.core.dist_goal("2") < 20)
    s.cmd("call_cancel", "2")
    assert until_dwell(s, "2")
    assert "취소된 요청" in s.core.dwell_info


def test_bell_stops_next_stop():
    s = mk()
    s.cmd("call", "4")
    s.run(30)
    s.cmd("bell")
    assert s.core.bell
    assert until_dwell(s, "2")
    assert not s.core.bell


def test_no_destination_waits_then_goes_home():
    s = Sim(Params(IDLE_MODE="home", IDLE_HOME="6", AWAIT_DEST_MAX_SEC=60))
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.run(10)
    assert s.state == "IDLE" and s.core.await_dest
    s.run(120)
    assert s.core.goal_key == "6" or s.core.cur_key == "6"


def test_door_hold_keeps_dwell():
    s = mk()
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.cmd("open_press")
    s.run(30)
    assert s.state == "DWELL"
    s.cmd("open_release")
    s.cmd("dest", "4")
    s.run(10)
    assert s.state in ("STARTING", "MOVING")


# ---------- 비상정지 / 실패 ----------
def test_estop_and_resume_continues():
    s = mk()
    s.cmd("call", "3")
    s.run(60)
    s.cmd("estop")
    assert s.state == "ESTOP"
    s.run(10)
    assert s.B.speed() == 0.0
    s.cmd("resume")
    s.run(1)
    assert s.state in ("STARTING", "MOVING")
    assert until_dwell(s, "3")


def test_estop_resume_blocked_while_door_open():
    s = mk()
    s.cmd("call", "3")
    s.run(60)
    s.cmd("estop")
    s.run(10)
    s.cmd("open")
    assert s.core.door_open
    s.cmd("resume")
    assert s.state == "ESTOP"
    s.cmd("close")
    s.cmd("resume")
    assert s.state != "ESTOP"


def test_depart_failure_then_retry():
    s = mk()
    s.B.fail_depart = 1
    s.cmd("call", "3")
    s.run(2)
    assert s.state == "HALTED"
    s.cmd("retry")
    assert until_dwell(s, "3")


def test_change_route_failure_serves_next_lap():
    s = mk()
    s.cmd("call", "5")
    s.run(20)
    s.B.fail_change = 1
    s.cmd("call", "3")
    assert until_dwell(s, "5")
    assert "3" in s.core.requests
    assert until_dwell(s, "3", limit=2000)


# ---------- 막힘 감지 ----------
def test_watchdog_stuck_reroute_then_alert_then_recover():
    s = mk(STUCK_SEC=20, STUCK_ALERT_SEC=40)
    s.cmd("call", "3")
    s.run(60)
    t = s.clock.now()
    s.B.stuck_windows.append((t, t + 70))
    s.run(30)
    assert events(s, "watchdog_stuck") and any(c[0] == "change" for c in s.B.calls)
    s.run(20)
    assert s.core.alert and "서 있음" in s.core.alert
    s.run(30)
    assert s.core.alert is None
    assert until_dwell(s, "3")


def test_watchdog_disengaged_reengages():
    s = mk()
    s.cmd("call", "3")
    s.run(60)
    s.B.disengage_at.append(s.clock.now())
    s.run(10)
    assert events(s, "watchdog_disengaged")
    assert s.B.is_autonomous()
    assert until_dwell(s, "3")


def test_watchdog_route_lost_resumes():
    s = mk()
    s.cmd("call", "4")
    s.run(60)
    s.B.route_lost_at.append(s.clock.now())
    s.run(10)
    assert events(s, "watchdog_route_lost")
    assert until_dwell(s, "4")


def test_normal_ride_has_no_watchdog_events():
    s = mk()
    for k in ("3", "5"):
        s.cmd("call", k)
    assert until_dwell(s, "5", limit=3000)
    assert not [e for e in s.core.log if e["event"].startswith("watchdog")]


# ---------- 유턴 판단 ----------
def oncoming(s, name, dur=30.0, speed=3.0, offset=(0.0, 0.0)):
    u = next(u for u in s.R.uturns if u["name"] == name)
    t = s.clock.now()
    s.B.scripted_objects.append({"x": u["mid"][0] + offset[0], "y": u["mid"][1] + offset[1],
                                 "speed": speed, "t0": t, "t1": t + dur})
    return u


def test_uturn_waits_for_oncoming_car():
    s = mk()
    s.cmd("call", "5")
    assert until_dwell(s, "5")
    go_to_uturn(s)
    oncoming(s, "library_corner", dur=30)
    s.run(10)
    assert s.core.hold_on and s.B.hold and s.B.speed() == 0.0
    assert s.core.snapshot()["uturn"]["status"] == "wait"
    s.run(30)                                   # 물체 사라짐 + 2초
    assert not s.core.hold_on
    assert until_dwell(s, "6")
    done = events(s, "uturn_done")
    assert done and done[0]["uturn"] == "library_corner" and done[0]["wait_s"] > 20
    assert not [e for e in s.core.log if e["event"].startswith("watchdog")]   # 유턴 대기는 막힘이 아님


def test_uturn_ignores_far_parked_car_and_own_mirror():
    s = mk()
    s.cmd("call", "5")
    assert until_dwell(s, "5")
    u = oncoming(s, "library_corner", dur=999, speed=0.0, offset=(20.0, 0.0))   # 반경 안이지만 서 있고 멀리
    ego = s.B.pose()
    s.B.scripted_objects.append({"x": ego[0], "y": ego[1], "speed": 0.0, "t0": 0, "t1": 1e9, "follow": True})
    go_to_uturn(s)
    for _ in range(400):                       # 미러 물체는 차를 따라다니게
        p = s.B.pose()
        s.B.scripted_objects[-1].update(x=p[0] + 1.5, y=p[1])
        s.step()
    assert not events(s, "uturn_hold")
    assert until_dwell(s, "6")
    assert u["name"] in [e["uturn"] for e in events(s, "uturn_done")]


def test_uturn_gate_off():
    s = mk(UTURN_GATE=False)
    s.cmd("call", "5")
    assert until_dwell(s, "5")
    go_to_uturn(s)
    oncoming(s, "library_corner", dur=999)
    assert until_dwell(s, "6")
    assert not events(s, "uturn_hold")


def test_estop_during_uturn_wait_then_resume_rechecks():
    s = mk()
    s.cmd("call", "5")
    assert until_dwell(s, "5")
    go_to_uturn(s)
    oncoming(s, "library_corner", dur=40)
    s.run(10)
    assert s.core.hold_on
    s.cmd("estop")
    s.run(3)
    s.cmd("resume")
    s.run(5)
    assert s.core.hold_on                       # 아직 차가 있으니 다시 기다림
    assert until_dwell(s, "6")


# ---------- 운행 방식 ----------
def test_circulate_keeps_looping_and_picks_up():
    s = mk(OPERATION="circulate")
    s.run(1)
    assert s.state in ("STARTING", "MOVING")
    s.run(1200)
    assert s.state != "IDLE"
    assert not [e for e in events(s, "arrive") if e["door"]]   # 요청 없으면 문 안 엶
    s.cmd("call", "4")
    assert until_dwell(s, "4")


def test_sprinter_route_runs():
    s = Sim(Params(IDLE_MODE="stay"), vehicle="sprinter")
    s.cmd("call", "6")
    assert until_dwell(s, "6", limit=1500)
    x, y = s.R.locations["6"]["goal"][:2]
    p = s.B.pose()
    assert math.hypot(p[0] - x, p[1] - y) < 0.5


# ---------- 유턴 판단: 물체 종류·움직임 ----------
def at_uturn():
    s = mk()
    s.cmd("call", "5")
    assert until_dwell(s, "5")
    return s, next(u for u in s.R.uturns if u["name"] == "library_corner")


def go_to_uturn(s, dest="6", near=30.0):
    """도착지를 누르고 유턴 들어가는 점 near m 앞까지 달림 (v3.3zb 는 도서관 북문 정류장에서 유턴까지 55 m)"""
    s.cmd("dest", dest)
    u = next(u for u in s.R.uturns if u["name"] == "library_corner")
    for _ in range(3000):
        p = s.B.pose()
        if p and math.dist(p[:2], u["entry"]) <= near:
            return
        s.step()
    raise AssertionError("유턴 앞까지 못 감")


def put(s, u, **o):
    o.setdefault("t0", s.clock.now())
    o.setdefault("x", u["mid"][0])
    o.setdefault("y", u["mid"][1])
    s.B.scripted_objects.append(o)


def test_uturn_parked_car_does_not_block():
    s = mk()
    u = next(u for u in s.R.uturns if u["name"] == "library_corner")
    put(s, u, cls="car", id="parked", t0=0)          # 처음부터 서 있던 차
    s.cmd("call", "5")
    assert until_dwell(s, "5")
    go_to_uturn(s)
    assert until_dwell(s, "6")
    assert not events(s, "uturn_hold")


def test_uturn_car_that_just_stopped_waits_then_treated_as_parked():
    s, u = at_uturn()
    go_to_uturn(s)
    s.run(7)                                          # 출발 직후
    put(s, u, cls="car", id="just_stopped")          # 지금 막 나타나 선 차
    s.run(3)
    assert s.core.hold_on and "막 선 차" in s.core.uturn["why"]
    assert until_dwell(s, "6")
    w = events(s, "uturn_release")[0]["wait_s"]
    assert 8 <= w <= 16                               # 주차로 볼 때까지(10초) + 비고 2초


def test_uturn_pedestrian_waits_while_walking():
    s, u = at_uturn()
    go_to_uturn(s)
    put(s, u, cls="pedestrian", id="walker", vx=0.0, vy=1.2, y=u["mid"][1] - 6, t1=s.clock.now() + 12)
    s.run(10)
    assert s.core.hold_on and "사람" in s.core.uturn["why"]
    assert until_dwell(s, "6")


def test_uturn_standing_pedestrian_eventually_ignored():
    s, u = at_uturn()
    go_to_uturn(s)
    s.run(7)
    put(s, u, cls="pedestrian", id="stander", x=u["mid"][0] + 6)
    s.run(3)
    assert s.core.hold_on
    assert until_dwell(s, "6")
    assert 13 <= events(s, "uturn_release")[0]["wait_s"] <= 20


def test_uturn_car_driving_away_does_not_block():
    s, u = at_uturn()
    # 유턴 자리 밖(15 m)에서 멀어지는 차
    put(s, u, cls="car", id="leaving", x=u["mid"][0] + 15, vx=5.0, vy=0.0)
    go_to_uturn(s)
    assert until_dwell(s, "6")
    assert not events(s, "uturn_hold")


def test_uturn_approaching_car_blocks():
    s, u = at_uturn()
    go_to_uturn(s)
    put(s, u, cls="car", id="coming", x=u["mid"][0] + 28, vx=-3.0, vy=0.0, t1=s.clock.now() + 20)
    s.run(10)
    assert s.core.hold_on and "움직이는 차" in s.core.uturn["why"]
    assert until_dwell(s, "6")


def test_uturn_cone_ignored_quickly():
    s, u = at_uturn()
    put(s, u, id="cone")                               # 종류 모름, 서 있음
    go_to_uturn(s)
    assert until_dwell(s, "6")
    hold = events(s, "uturn_release")
    assert not hold or hold[0]["wait_s"] <= 6


def test_uturn_moving_thing_never_forced_but_alerts():
    s, u = at_uturn()
    go_to_uturn(s)
    put(s, u, cls="bicycle", id="circling", speed=2.0, t1=s.clock.now() + 90)   # 유턴 자리에서 계속 움직임
    s.run(75)
    assert s.core.hold_on and s.core.alert and "움직이는" in s.core.alert
    assert not events(s, "uturn_force")
    assert until_dwell(s, "6")
    assert s.core.alert is None


def test_park_mode_goes_to_bay_and_leaves_on_call():
    R = Route()
    gx, gy, qz, qw = R.locations["6"]["goal"]
    park = {"name": "시험 대기칸", "after": "6", "goal": (gx + 12.0, gy + 9.0, qz, qw)}   # 가짜에서는 개성재 뒤 20 m
    s = Sim(Params(IDLE_MODE="park", IDLE_PARK=park, IDLE_TO_PARK_SEC=10))
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.cmd("dest", "3")
    assert until_dwell(s, "3")
    assert s.run(1500, until=lambda s: s.core.at_park and s.state == "IDLE")
    assert not s.core.door_open
    s.cmd("call", "1")
    assert until_dwell(s, "1")
    assert not s.core.at_park


def test_default_idle_home_is_main_gate():
    # 개성재는 한 방향 1차로(뒤차가 못 지나감), 정문은 같은 방향 2차로 -> 정문에서 대기
    assert Params().IDLE_HOME == "1"
    s = Sim(Params(IDLE_MODE="park", IDLE_PARK=None, IDLE_TO_PARK_SEC=10, INITIAL_KEY="2"))
    s.run(30)
    assert s.core.goal_key == "1" or s.core.cur_key == "1"


def test_park_mode_without_bay_falls_back_to_home():
    s = Sim(Params(IDLE_MODE="park", IDLE_PARK=None, IDLE_HOME="6", IDLE_TO_PARK_SEC=10))
    s.run(30)
    assert s.core.goal_key == "6"


# ---------- 이유 있는 정지 (제어·Autoware) ----------
def moving_to_3():
    s = mk()
    s.cmd("call", "3")
    s.run(60)
    assert s.state == "MOVING"
    return s


def test_crosswalk_stop_is_not_stuck():
    s = moving_to_3()
    s.B.factors = ["crosswalk"]
    s.run(60)
    assert not events(s, "watchdog_stuck")
    assert not any(c[0] == "change" for c in s.B.calls)       # 경로를 다시 걸지 않음
    assert s.core.snapshot()["stop_why"] == "횡단보도"
    s.B.factors = []
    assert until_dwell(s, "3")
    assert s.core.alert is None


def test_safety_hold_too_long_alerts_with_reason():
    s = moving_to_3()
    s.B.control = {"state": "HOLD", "reason": "보행자"}
    s.run(95)
    assert s.core.alert and "안전 감시 정지 유지 (보행자)" in s.core.alert
    assert not any(c[0] == "change" for c in s.B.calls)
    s.B.control = {"state": "CRUISE"}
    assert until_dwell(s, "3")
    assert s.core.alert is None


def test_unknown_stop_still_reroutes():
    s = moving_to_3()
    t = s.clock.now()
    s.B.stuck_windows.append((t, t + 30))
    s.run(25)
    assert events(s, "watchdog_stuck")


def test_uturn_hold_through_control_keeps_autonomous():
    s, u = at_uturn()
    s.B.hold_via = "control"
    go_to_uturn(s)
    put(s, u, cls="car", id="coming", speed=3.0, t1=s.clock.now() + 25)
    s.run(15)
    assert s.core.hold_on and s.B.is_autonomous()
    assert s.B.control["state"] == "HOLD"
    assert until_dwell(s, "6")
    assert not [e for e in s.core.log if e["event"].startswith("watchdog")]


# ---------- 규민 handoff 문제 대응 ----------
def test_stop_short_of_goal_counts_as_arrival():
    s = mk()
    s.B.short_stop_m = 5.0                       # 목표 5 m 앞에서 서고 ARRIVED 안 옴
    s.cmd("call", "3")
    assert until_dwell(s, "3", limit=1500)
    e = events(s, "arrive_near")
    assert e and 2.0 < e[0]["dist_m"] < 6.0          # 가짜 길은 꺾은선이라 직선거리는 조금 짧음
    assert events(s, "served_station")[0]["stop"] == "3"
    assert not events(s, "watchdog_stuck")       # 경로 다시 걸기 전에 도착 처리


def test_far_stop_is_not_arrival():
    s = mk()
    s.B.short_stop_m = 15.0                      # 15 m 앞은 도착 아님 -> 막힘 처리
    s.cmd("call", "3")
    s.run(400)
    assert not events(s, "arrive_near")
    assert events(s, "watchdog_stuck")


def test_planner_death_stops_and_waits_for_retry():
    s = mk()
    s.cmd("call", "4")
    s.run(60)
    t = s.clock.now()
    s.B.planner_dead.append((t, t + 30))         # 30초 동안 계획 컨테이너 죽음 (차는 마지막 경로로 계속 감)
    s.run(5)
    assert s.state == "HALTED" and "경로 계획" in s.core.alert
    assert ("stop",) in s.B.calls and not s.B.is_autonomous()
    assert events(s, "watchdog_planner_dead")
    s.run(30)                                    # 다시 띄움 -> 경로 사라짐
    s.cmd("retry")
    assert until_dwell(s, "4")


def test_route_changes_are_spaced():
    s = mk()
    s.cmd("call", "6")
    s.run(1)
    s.cmd("call", "5")                           # 출발 바로 뒤에 가는 길 정류장 두 곳이 눌림
    s.cmd("call", "4")
    s.run(1)
    assert not [c for c in s.B.calls if c[0] == "change"]   # 출발한 지 4초 안이라 아직 안 바꿈
    s.run(4)
    assert [c for c in s.B.calls if c[0] == "change"]
    assert until_dwell(s, "4")


# ---------- 차 안 버튼 (12/15 다시 봄) ----------
def leaving_yangseong():
    """양성재에서 타고 도착지(도서관 남문)를 누른 뒤 문 닫음 -> 아직 정류장에 서 있는 출발 직전"""
    s = mk()
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.cmd("dest", "4")
    s.cmd("close")
    s.run(10, until=lambda s: s.core.state in ("STARTING", "MOVING"))
    s.run(0.5)
    assert s.B.speed() <= 0.3
    return s


def msgs(s, n=3):
    return [m["text"] for m in s.core.snapshot(0)["msgs"]][-n:]


def test_open_reopens_while_still_at_stop():
    s = leaving_yangseong()
    s.cmd("open")
    assert s.state == "DWELL" and s.core.dwell_key == "2" and s.core.door_open
    assert events(s, "reopen")
    assert until_dwell(s, "4")                     # 다시 닫히면 원래 도착지로


def test_bell_cleared_when_door_reopens_here():
    # 출발 직전 하차벨(다음 정류장) -> 같은 정류장에서 문이 다시 열림 -> 하차벨 꺼짐, 다음 정류장(후문)을 건너뛰고 도착지(4)로
    s = leaving_yangseong()
    s.cmd("bell")
    assert s.core.bell
    s.cmd("open")
    assert s.state == "DWELL" and s.core.dwell_key == "2" and not s.core.bell
    assert events(s, "bell_cleared")
    assert until_dwell(s, "4")
    assert not [e for e in s.core.log if e["event"] == "arrive" and e["stop"] == "3"]


def test_station_call_and_dest_here_reopen():
    s = leaving_yangseong()
    s.cmd("call", "2")                             # 뛰어온 사람이 정류장 버튼
    assert s.state == "DWELL" and s.core.dwell_key == "2"
    s = leaving_yangseong()
    s.cmd("dest", "2")                             # 차 안에서 "여기 내릴래요"
    assert s.state == "DWELL" and s.core.dwell_key == "2"
    assert "2" not in s.core.requests or not s.core.requests["2"]["dest"]


def test_open_refused_once_moving():
    s = leaving_yangseong()
    s.run(15)
    assert s.B.speed() > 1.0
    s.cmd("open")
    assert s.state == "MOVING" and not s.core.door_open
    assert "주행 중" in msgs(s, 1)[0]


def test_bell_while_waiting_at_stop_opens_here():
    s = mk()
    s.run(2)
    s.cmd("bell")                                   # 정문에 서 있는데 하차벨 = 여기서 내림 (다음 정류장으로 가면 안 됨)
    assert s.state == "DWELL" and s.core.dwell_key == "1"
    s = mk()
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.run(40)                                       # 도착지 없이 문 닫고 기다리는 중
    assert s.state == "IDLE" and s.core.await_dest
    s.cmd("bell")
    assert s.state == "DWELL" and s.core.dwell_key == "2"


def test_close_messages_match_situation():
    s = mk()
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.cmd("close")                                  # 갈 곳 없음 -> 문만 닫고 기다림
    assert "기다립니다" in msgs(s, 1)[0]
    s = mk()
    s.cmd("call", "3")
    s.run(20)
    s.cmd("estop")
    s.run(5)
    s.cmd("close")
    assert "비상정지" in msgs(s, 1)[0]


def test_open_when_halted_at_stop():
    """출발 실패로 정류장에 멈춰 있으면 문을 열어 내리게 하고, 닫으면 다시 출발해 봄"""
    s = mk()
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.B.fail_depart = 1
    s.cmd("dest", "4")
    s.cmd("close")
    s.run(10, until=lambda s: s.core.state == "HALTED")
    assert s.state == "HALTED"
    assert "도서관남문으로 출발 실패" in " ".join(msgs(s, 3))
    s.cmd("open")
    assert s.state == "DWELL" and s.core.dwell_key == "2" and s.core.door_open
    s.cmd("close")
    assert until_dwell(s, "4")                     # 다시 출발해서 원래 도착지로


def test_bell_when_halted_at_stop_opens_here():
    """출발 실패로 정류장에 멈춰 있을 때 하차벨 = 여기서 문 열기 (문 열림 버튼과 같음)"""
    s = mk()
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.B.fail_depart = 1
    s.cmd("dest", "4")
    s.cmd("close")
    s.run(10, until=lambda s: s.core.state == "HALTED")
    s.cmd("bell")
    assert s.state == "DWELL" and s.core.dwell_key == "2" and s.core.door_open and not s.core.bell
    s.cmd("close")
    assert until_dwell(s, "4")


def test_open_refused_when_halted_mid_road():
    s = mk()
    s.cmd("call", "3")
    s.run(60, until=lambda s: s.core.dist_goal("1") > 50)
    s.B.stuck_windows.append((s.clock.now(), s.clock.now() + 600))
    s.run(10, until=lambda s: s.B.speed() < 0.05)
    with s.core.lock:
        s.core.state = "HALTED"                    # 길 가운데서 멈춘 상태 흉내
    s.cmd("open")
    assert not s.core.door_open
    assert "정류장이 아닌 곳에서 멈춰" in msgs(s, 1)[0]


def test_reopen_when_real_stop_is_off_target():
    """실차처럼 정류장 목표점에서 5 m 떨어져 섰어도, 문 연 자리에서 안 움직였으면 출발 직전 문열림으로 다시 엶"""
    s = leaving_yangseong()
    gx, gy = s.core.goal_xy("2")
    real = s.core.goal_xy
    s.core.goal_xy = lambda k: (gx + 5.0, gy) if k == "2" else real(k)
    s.cmd("open")
    assert s.state == "DWELL" and s.core.dwell_key == "2"


def _lead_trial(v, stop_after=None):
    s = Sim(Params(IDLE_MODE="stay"), control=True)
    s.cmd("call", "3")
    s.run(200, until=lambda s: s.B.speed() > 4.1)
    t = s.clock.now()
    o = {"id": "bike", "cls": "bicycle", "s0": s.B.s_now() + 4.676 + 15.0, "v": v, "t0": t, "t1": t + 300}
    if stop_after:
        o["stop_t"] = t + stop_after
    s.B.lead_objects.append(o)
    gaps = []
    for _ in range(600):
        s.run(0.1)
        ts = min(s.clock.now(), o.get("stop_t", 1e18))
        gaps.append(o["s0"] + v * (ts - t) - (s.B.s_now() + 4.676))
    return s, gaps


def test_follow_bike_at_its_speed():
    """앞에서 같은 방향으로 가는 자전거: 실시간 속도로 따라가고 간격 = 3 m + 1.5 초 x 속도 근처"""
    s, gaps = _lead_trial(3.0)
    assert abs(s.B.speed() - 3.0) < 0.3
    assert 6.5 < gaps[-1] < 10.0
    assert "FOLLOW" in (s.B.ctrl.state.get("reason") or "")


def test_follow_bike_stops_suddenly():
    s, gaps = _lead_trial(3.0, stop_after=20)
    assert s.B.speed() < 0.05
    assert min(gaps) > 2.5                          # 앞 자전거가 갑자기 서도 안 닿음


def test_halt_by_safety_retries_when_clear():
    """안전 감시가 앞 물체로 붙잡아 출발 실패 -> 물체가 치워지면 저절로 다시 출발"""
    s = mk()
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    s.B.control = {"state": "HOLD", "reason": "BRAKE:car1 gap=2.0m"}
    s.B.fail_depart = 1
    s.cmd("dest", "3")
    s.cmd("close")
    s.run(10, until=lambda s: s.core.state == "HALTED")
    assert s.state == "HALTED" and s.core.halt_by_safety
    assert "치워지면" in msgs(s, 1)[0]
    s.run(5)
    assert s.state == "HALTED"                      # 아직 붙잡혀 있음
    s.B.control = {"state": "CRUISE", "reason": ""}
    assert until_dwell(s, "3", 300)


# ---------- 문 열리고 닫히는 시간 (12/16) ----------
def _to_closing(s, key):
    assert until_dwell(s, key)
    assert s.run(60, until=lambda s: s.core.door_phase == "closing")
    assert s.state == "DWELL" and s.core.door_open      # 닫히는 중엔 아직 정차


def test_door_takes_time_and_car_waits_until_closed():
    s = mk()
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    assert s.core.door_phase == "opening"
    s.run(s.core.P.DOOR_MOVE_SEC + 1.5)                         # 판단 주기(약 1초) 여유
    assert s.core.door_phase == "open"
    _ = s.run(60, until=lambda s: s.core.door_phase == "closing")
    t0 = s.core.now()
    assert s.run(30, until=lambda s: s.state != "DWELL")
    assert s.core.now() - t0 >= s.core.P.DOOR_MOVE_SEC - 0.2   # 다 닫힌 뒤에야 정차 끝
    assert not s.core.door_open


def test_open_button_while_closing_reopens():
    s = mk()
    s.cmd("call", "2")
    _to_closing(s, "2")
    s.cmd("open")
    assert s.core.door_phase == "opening" and s.state == "DWELL"
    assert events(s, "door_reverse")
    s.run(s.core.P.DOOR_MOVE_SEC + 1.5)
    assert s.core.door_phase == "open" and s.state == "DWELL"


def test_hall_call_and_bell_while_closing_reopen():
    s = mk()
    s.cmd("call", "2")
    _to_closing(s, "2")
    s.cmd("call", "2")                       # 밖에서 같은 정류장 호출
    assert s.core.door_phase == "opening"
    s2 = mk()
    s2.cmd("call", "2")
    _to_closing(s2, "2")
    s2.cmd("bell")                           # 차 안 하차벨
    assert s2.core.door_phase == "opening" and s2.state == "DWELL"


def test_door_time_zero_keeps_old_behavior():
    s = mk(DOOR_MOVE_SEC=0.0)
    s.cmd("call", "2")
    assert until_dwell(s, "2")
    assert s.core.door_phase == "open"
    assert s.run(30, until=lambda s: s.state != "DWELL")
    assert s.core.door_phase == "closed"
