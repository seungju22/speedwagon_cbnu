"""2대 운행 시험 (가짜 시뮬레이터)."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from shuttle.core import Params            # noqa: E402
from shuttle.fleet import FleetSim         # noqa: E402
from shuttle.stops import Route            # noqa: E402


def dwell(v, k):
    return lambda f: v.core.state == "DWELL" and v.core.dwell_key == k


def test_reverse_route_is_mirror_order():
    r = Route(vehicle="sprinter", reverse=True)
    assert r.order == ["1", "6", "5", "4", "3", "2"]
    assert 3900 < r.loop_m < 3990        # v3.3zb: 정문은 같은 쪽 승강장, 후문은 12/15 부터 정방향과 같은 승강장
    assert r.uturns == []


def test_opposite_up_down_buttons_go_to_each_direction():
    f = FleetSim("opposite")
    assert f.call("6", "down") == "B"
    assert f.call("3", "up") == "A"
    A, B = f.vehicles
    assert f.run(400, until=dwell(B, "6"))       # 반대 방향은 정문 다음이 바로 개성재
    assert f.run(600, until=dwell(A, "3"))


def test_same_direction_dispatches_nearest():
    f = FleetSim("same")
    A, B = f.vehicles
    assert B.core.cur_key == "3"
    assert f.call("4") == "B"                    # 후문에 있는 B 가 더 가까움
    assert f.call("2") == "A"


def test_idle_shuttle_makes_way_on_shared_platform():
    f = FleetSim("opposite", Params(IDLE_MODE="stay"))
    A, B = f.vehicles
    f.call("6", "up")                            # A 를 개성재로 보내 거기서 놀게 함
    assert f.run(2000, until=lambda f: A.core.state == "IDLE" and A.core.cur_key == "6")
    f.call("6", "down")                          # B 도 같은 승강장(개성재)에 서야 함
    assert f.run(400, until=dwell(B, "6"))
    assert any(e["event"] == "make_way" for e in A.core.log)
    assert any(e["event"] == "platform_yield" for e in B.core.log)
    assert not any(e["event"].startswith("watchdog") for v in f.vehicles for e in v.core.log)


def test_other_shuttle_counts_as_oncoming_at_uturn():
    f = FleetSim("opposite")
    A, B = f.vehicles
    u = next(u for u in A.R.uturns if u["name"] == "library_corner")
    # B 를 유턴 한가운데 세워 둔 것처럼 (움직이는 중)
    B.B.extra_objects = []
    A.B.scripted_objects.append({"id": "shuttle_B", "cls": "bus", "x": u["mid"][0], "y": u["mid"][1],
                                 "speed": 3.0, "t0": 0, "t1": 1e9})
    A.core.station_button("5")                  # A(정방향)를 유턴 앞 정류장(도서관 북문)으로 바로 부름
    assert f.run(1500, until=dwell(A, "5"))
    A.core.dest_button("6")
    f.run(30)
    assert A.core.hold_on
