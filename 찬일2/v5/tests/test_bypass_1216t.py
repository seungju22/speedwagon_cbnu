"""[12/16t] 우회: 차로를 막고 안 비키는 사람 -> 멀리 서서 기다렸다가, 오래 걸리고 안전하고 공간이 있을 때만 옆으로 비켜 지나감.
안전하지 않거나 공간이 없으면 계속 기다림. (CARLA 없이, 곧은 길 +x)"""
import math

from shuttle.control_loop import sv

DT = 0.1
FO = sv.CFG["front_offset"]


def ped(x, y, oid="p", vx=0.0, vy=0.0):
    return sv.Obj(id=oid, x=x, y=y, vx=vx, vy=vy, r=0.4, cls="pedestrian")


def car(oid, x, y, vx=0.0, yaw=0.0):
    return sv.Obj(id=oid, x=x, y=y, vx=vx, r=2.25, cls="car", yaw=yaw, hl=2.25, wd=0.95)


def straight(y0=0.0, x0=-10.0, length=80.0):
    return sv.Path([(x0 + k, y0) for k in range(int(length) + 1)])


def shifted(off, x_start=2.0, x_end=8.0, x0=-10.0, length=80.0):
    """x_start~x_end 에서 옆으로 off 만큼 옮겨진 경로 (Autoware side_shift 흉내)"""
    pts = []
    for k in range(int(length) + 1):
        x = x0 + k
        f = 0.0 if x <= x_start else 1.0 if x >= x_end else (x - x_start) / (x_end - x_start)
        pts.append((x, off * f))
    return sv.Path(pts)


def run(s, t0, secs, ego_fn, path_fn, objs_fn, cam=None):
    out, t = [], t0
    s.byp.cam = CAM_OK if cam is None else cam
    for _ in range(int(secs / DT)):
        d = s.step(t, ego_fn(t), path_fn(t), objs_fn(t))
        out.append(dict(t=round(t, 1), tier=d.tier, cap=d.cap, st=s.byp.st, off=s.byp_out["off"], why=s.byp.why,
                        reason=d.reason, hold=s.hold))
        t += DT
    return out, t


STILL = lambda t: (0.0, 0.0, 0.0, 0.0)
PX = FO + 0.4 + 8.0           # 앞범퍼 8 m 앞에 선 사람 (bypass_stand)
CAM_OK = dict(ok=True, veh=[], fwd=4.3)   # 앞 카메라 켜짐, 맞은편 차량 없음


def test_waits_then_shifts_then_passes_then_returns():
    s = sv.Supervisor(stops={})
    P = ped(PX, 0.0)
    out, t = run(s, 0.0, 10.0, STILL, lambda t: straight(), lambda t: [P])
    assert all(r["cap"] == 0.0 or r["cap"] < 0.5 for r in out)             # 서서 기다림
    shift = [r for r in out if r["off"] is not None and r["off"] > 0]
    assert len(shift) == 1 and 7.9 <= shift[0]["t"] <= 8.5, shift          # 8 s 기다린 뒤 한 번 요청
    off = shift[0]["off"]
    assert 2.4 < off < 3.0
    assert out[-1]["st"] == "SHIFT" and out[-1]["cap"] == 0.0              # 경로가 옮겨지기 전에는 출발 안 함
    # Autoware 가 옮긴 경로를 냄 -> PASS, 지나가는 속도
    out2, t = run(s, t, 3.0, STILL, lambda t: shifted(off), lambda t: [P])
    assert out2[-1]["st"] == "PASS", out2[-1]
    assert abs(out2[-1]["cap"] - sv.CFG["bypass_kmh"] / 3.6) < 0.05
    assert not out2[-1]["hold"]
    # 사람 옆을 지나 뒤로 빠짐 -> 원래 차로로 (off 0)
    def ego(tt):
        return (min(4.0 + (tt - t) * 2.2, PX + 6.0), off, 0.0, 2.2)
    out3, _ = run(s, t, 8.0, ego, lambda t: shifted(off, x_start=-20, x_end=-15), lambda t: [P])
    assert any(r["off"] == 0.0 for r in out3) and out3[-1]["st"] == "IDLE"


def test_keeps_waiting_when_oncoming_in_bypass_lane():
    s = sv.Supervisor(stops={})
    P = ped(PX, 0.0)
    onc = lambda t: car("onc", 45.0 - 1.0 * t, 3.3, vx=-1.0, yaw=math.pi)     # 왼쪽 차로로 천천히 마주 옴
    out, _ = run(s, 0.0, 20.0, STILL, lambda t: straight(), lambda t: [P, onc(t)])
    assert not any(r["off"] for r in out)
    assert out[-1]["st"] == "WAIT" and "안전하지 않음" in out[-1]["why"]
    assert out[-1]["cap"] < 0.5


def test_keeps_waiting_when_no_space():
    s = sv.Supervisor(stops={})
    P = ped(PX, 1.2)                                       # 차로 왼쪽에 서 있음 -> 왼쪽으로 3.9 m 넘게 옮겨야 함
    out, _ = run(s, 0.0, 20.0, STILL, lambda t: straight(), lambda t: [P])
    assert not any(r["off"] for r in out)
    assert out[-1]["st"] == "WAIT" and "공간 없음" in out[-1]["why"]


def test_cancels_when_autoware_cannot_shift():
    s = sv.Supervisor(stops={})
    P = ped(PX, 0.0)
    out, _ = run(s, 0.0, 20.0, STILL, lambda t: straight(), lambda t: [P])   # 경로가 안 옮겨짐
    assert any(r["off"] and r["off"] > 0 for r in out)
    assert any(r["off"] == 0.0 for r in out)                                # 취소
    assert out[-1]["st"] in ("WAIT", "SHIFT") and all(r["cap"] < 0.5 for r in out)


def test_no_bypass_when_person_walks_away_before_wait():
    s = sv.Supervisor(stops={})
    out, _ = run(s, 0.0, 12.0, STILL, lambda t: straight(),
                 lambda t: [ped(PX, 0.0)] if t < 4.0 else [ped(PX, -4.0 - t)])   # 4 s 뒤 인도로 감
    assert not any(r["off"] for r in out)
    assert out[-1]["st"] == "IDLE"


def test_stands_off_far_before_waiting():
    # 달려오다가 사람 앞 10 m 근처에서 섬 (원래는 3 m)
    s = sv.Supervisor(stops={})
    P = ped(40.0, 0.0)
    d = s.step(0.0, (40.0 - FO - 0.4 - 8.2, 0.0, 0.0, 0.0), straight(), [P])
    assert d.tier >= 2 and d.cap < 1.0


def test_bypass_off_keeps_old_behaviour():
    s = sv.Supervisor(cfg=dict(bypass=0), stops={})
    P = ped(PX, 0.0)
    out, _ = run(s, 0.0, 15.0, STILL, lambda t: straight(), lambda t: [P])
    assert not any(r["off"] for r in out) and out[-1]["st"] == "IDLE"


def test_walking_person_ahead_bypassed_while_following_slowly():
    s = sv.Supervisor(stops={})
    walk = lambda t: ped(PX + 1.0 * t, 0.0, vx=1.0)               # 같은 방향으로 1 m/s
    follow = lambda t: (1.0 * t, 0.0, 0.0, 1.0)                    # 셔틀도 1 m/s 로 뒤따름
    out, _ = run(s, 0.0, 10.0, follow, lambda t: straight(length=120), lambda t: [walk(t)])
    assert any(r["off"] and r["off"] > 0 for r in out)            # 8 s 뒤 우회 요청


def test_camera_only_echo_in_bypass_lane_does_not_block():
    s = sv.Supervisor(stops={})
    P = ped(PX, 0.0)
    cam = sv.Obj(id="cam0", x=PX + 8.0, y=2.5, r=0.4, cls="pedestrian", src="cam")
    out, _ = run(s, 0.0, 10.0, STILL, lambda t: straight(), lambda t: [P, cam])
    assert any(r["off"] and r["off"] > 0 for r in out)


def test_pass_continues_when_person_briefly_lost():
    s = sv.Supervisor(stops={})
    P = ped(PX, 0.0)
    out, t = run(s, 0.0, 9.0, STILL, lambda t: straight(), lambda t: [P])
    off = s.byp.off
    out2, t = run(s, t, 1.0, STILL, lambda t: shifted(off), lambda t: [P])
    assert s.byp.st == "PASS"
    # 지나가기 시작한 뒤 2 s 동안 인지에서 빠짐 -> 끝내지 않음 (사람은 아직 앞)
    t1 = t
    ego = lambda tt: (min(2.0 + (tt - t1) * 2.2, PX + 8.0), off, 0.0, 2.2)
    out3, t = run(s, t, 2.0, ego, lambda t: shifted(off, x_start=-20, x_end=-15), lambda t: [])
    assert all(r["st"] == "PASS" for r in out3) and not any(r["off"] == 0.0 for r in out3)
    out4, _ = run(s, t, 6.0, ego, lambda t: shifted(off, x_start=-20, x_end=-15), lambda t: [P])
    assert out4[-1]["st"] == "IDLE" and any(r["off"] == 0.0 for r in out4)



# ---------------------------------------------------------------- 12/16t 맞은편 차로 안전: 카메라·시간 여유
def test_no_bypass_without_camera():
    # 카메라가 꺼지면 맞은편 차로를 인지 거리(35 m)까지만 확인 -> 지나가는 동안 올 수 있는 차를 못 봄 -> 계속 기다림
    s = sv.Supervisor(stops={})
    out, _ = run(s, 0.0, 20.0, STILL, lambda t: straight(), lambda t: [ped(PX, 0.0)], cam=dict(ok=False, veh=[], fwd=4.3))
    assert not any(r["off"] for r in out)
    assert "카메라 꺼짐" in out[-1]["why"]


def test_no_bypass_when_camera_sees_oncoming_far():
    # 인지(35 m) 밖, 카메라에만 60 m 앞 맞은편 차로 차량 (왼쪽 2.6 m 쯤 = 방향 +2.5도) -> 기다림
    s = sv.Supervisor(stops={})
    cam = dict(ok=True, veh=[(60.0, 2.5)], fwd=4.3)
    out, _ = run(s, 0.0, 20.0, STILL, lambda t: straight(), lambda t: [ped(PX, 0.0)], cam=cam)
    assert not any(r["off"] for r in out)
    assert "카메라에 맞은편 차량" in out[-1]["why"]


def test_camera_vehicle_on_own_roadside_does_not_block():
    # 카메라 차량이 오른쪽 길가(옆 -6 m)에 서 있음 -> 맞은편 차로 아님 -> 우회
    s = sv.Supervisor(stops={})
    cam = dict(ok=True, veh=[(40.0, -8.6)], fwd=4.3)
    out, _ = run(s, 0.0, 10.0, STILL, lambda t: straight(), lambda t: [ped(PX, 0.0)], cam=cam)
    assert any(r["off"] and r["off"] > 0 for r in out)


def _to_pass(s):
    P = ped(PX, 0.0)
    out, t = run(s, 0.0, 9.0, STILL, lambda t: straight(), lambda t: [P])
    off = s.byp.off
    out, t = run(s, t, 1.0, STILL, lambda t: shifted(off), lambda t: [P])
    assert s.byp.st == "PASS"
    return P, off, t


def test_oncoming_appears_before_leaving_lane_cancels():
    s = sv.Supervisor(stops={})
    P, off, t = _to_pass(s)
    onc = car("onc", 30.0, 3.3, vx=-5.0, yaw=math.pi)
    out, _ = run(s, t, 0.5, STILL, lambda t: shifted(off), lambda t: [P, onc])      # 셔틀은 아직 제자리 (옆으로 안 나감)
    assert any(r["off"] == 0.0 for r in out) and out[-1]["st"] == "WAIT"


def test_oncoming_far_while_shifted_keeps_going():
    s = sv.Supervisor(stops={})
    P, off, t = _to_pass(s)
    ego = lambda tt: (PX - 3.0, off, 0.0, 3.0)                                       # 이미 옆으로 나와 사람 옆 근처
    onc = car("onc", PX + 40.0, 3.3, vx=-5.0, yaw=math.pi)                           # 아직 멀리
    out, _ = run(s, t, 0.5, ego, lambda t: shifted(off, x_start=-20, x_end=-15), lambda t: [P, onc])
    assert out[-1]["st"] == "PASS" and out[-1]["cap"] > 1.0                           # 멈추지 않고 끝까지


def test_oncoming_close_while_shifted_stops_in_place():
    s = sv.Supervisor(stops={})
    P, off, t = _to_pass(s)
    ego = lambda tt: (PX - 3.0, off, 0.0, 3.0)
    onc = car("onc", PX + 12.0, 3.3, vx=-5.0, yaw=math.pi)                           # 가까움
    out, _ = run(s, t, 0.5, ego, lambda t: shifted(off, x_start=-20, x_end=-15), lambda t: [P, onc])
    assert out[-1]["cap"] == 0.0 and "멈춤" in out[-1]["why"]
