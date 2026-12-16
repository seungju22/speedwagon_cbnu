"""[12/16t] CARLA 12/16 저녁 검증에서 본 두 가지를 CARLA 없이 재현

1) 서 있는 셔틀 옆(궤적 기준 3.35 m)을 같은 방향으로 지나가는 차 -> 예전엔 (b) 움직이는 물체 예측이 차를 반경 2.25 m 원으로 봐서
   EMERGENCY + HOLD. 이제 직사각형으로 보므로 많아야 CAUTION
2) HOLD 를 건 차가 떠나는 동안 옆으로 마주 오는 다른 차(ONCOMING, gap 0 m)가 지나감 -> 예전엔 디바운스된 tier(BRAKE) 와
   다른 차의 gap 0 이 섞여 hold_gap=0 -> HOLD OFF 때 'vanished at bumper' 잠금 오발
"""
import math

from shuttle.control_loop import sv

DT = 0.1
EGO = (0.0, 0.0, 0.0, 0.0)        # 서 있음, +x 방향
FO = sv.CFG["front_offset"]


def car(oid, x, y, vx=0.0, yaw=0.0):
    return sv.Obj(id=oid, x=x, y=y, vx=vx, vy=0.0, r=2.25, cls="car", yaw=yaw, hl=2.25, wd=0.95)


def straight(length=40.0):
    return sv.Path([(k * 1.0, 0.0) for k in range(int(length) + 1)])


def run(objs_fn, secs, path=None):
    s = sv.Supervisor(stops={})
    t, out = 0.0, []
    for _ in range(int(secs / DT)):
        d = s.step(t, EGO, path or straight(), objs_fn(t))
        out.append((round(t, 1), d.tier, d.gap, d.obj, s.hold, d.reason))
        t += DT
    return s, out


def test_car_passing_alongside_stopped_shuttle_no_emergency():
    # 뒤 6 m 에서 4 m/s 로 셔틀 왼쪽 3.35 m 를 지나 앞 20 m 까지
    s, out = run(lambda t: [car("p", -6.0 + 4.0 * t, 3.35, vx=4.0)], 7.0)
    assert max(r[1] for r in out) <= 1, [r for r in out if r[1] >= 2][:3]
    assert not any(r[4] for r in out)


def test_car_crossing_in_front_still_brakes():
    # 회귀: 셔틀 앞 8 m 를 가로지르는 차는 여전히 BRAKE 이상
    def objs(t):
        return [sv.Obj(id="x", x=FO + 6.0, y=12.0 - 4.0 * t, vx=0.0, vy=-4.0, r=2.25, cls="car",
                       yaw=-math.pi / 2, hl=2.25, wd=0.95)]
    s, out = run(objs, 4.0)
    assert max(r[1] for r in out) >= 2


def test_car_cutting_in_ahead_still_brakes():
    # 회귀: 옆 차로에서 셔틀 앞으로 비스듬히 끼어드는 차 (옆 3.35 m -> 0 m)
    def objs(t):
        y = max(3.35 - 1.5 * t, 0.0)
        return [sv.Obj(id="c", x=FO + 3.0 + 1.0 * t, y=y, vx=1.0, vy=-1.5 if y > 0 else 0.0, r=2.25, cls="car",
                       yaw=-0.5, hl=2.25, wd=0.95)]
    s, out = run(objs, 4.0)
    assert max(r[1] for r in out) >= 2


def test_no_vanish_latch_when_held_car_leaves_and_oncoming_passes():
    ahead = FO + 2.25 + 0.8          # 범퍼 앞 0.8 m 에 선 차

    def objs(t):
        o = []
        if t < 2.0:
            o.append(car("held", ahead, 0.0))
        elif t < 2.6:
            o.append(car("held", ahead + 8.0 * (t - 2.0), 0.0, vx=8.0))      # 앞으로 떠나 곧 인지 밖으로
        # 맞은편 차로로 마주 오는 차: 왼쪽 4.7 m, t=2~3.5 동안 셔틀 바로 옆 (CAUTION, gap 0 m)
        o.append(car("onc", 18.0 - 6.0 * t, 4.7 + 0.95 + 1.0, vx=-6.0, yaw=math.pi))
        return o

    s, out = run(objs, 9.0)
    assert out[2][4], "HOLD 가 걸려야 함"
    assert any(r[3] == "onc" and r[2] < 0.5 and r[1] >= 2 for r in out), "재현 조건: 디바운스 tier 에 마주 오는 차 gap 0"
    assert not out[-1][4], "차가 떠나면 HOLD 풀려야 함"
    assert s.hold_gap > sv.CFG["vanish_gap"], s.hold_gap


def test_vanish_latch_still_when_object_disappears_at_bumper():
    # 회귀: 범퍼 앞 0.3 m 물체가 갑자기 사라지면(밑으로 들어감 등) 여전히 잠금 조건
    ahead = FO + 2.25 + 0.3
    s, out = run(lambda t: [car("held", ahead, 0.0)] if t < 2.0 else [], 5.0)
    assert not out[-1][4]
    assert s.hold_gap <= sv.CFG["vanish_gap"] and getattr(s, "hold_vanished", True)


# ---------------------------------------------------------------- 12/16t 막힘 풀기 (path_optimizer 'outside drivable area')
def _unstick_run(seq):
    u = sv.Unstick(dict(sv.CFG))
    out = []
    for now, ego, wall, free in seq:
        out.append(u.step(now, ego, wall, free))
    return out


def test_unstick_turns_off_after_wait_then_on_after_move():
    seq = [(t * 0.1, (0.0, 0.0, 0.0, 0.0), True, True) for t in range(50)]          # 5 s 서 있음 + 벽
    seq += [(5.0 + t * 0.1, (t * 0.3, 0.0, 0.0, 3.0), False, True) for t in range(1, 80)]   # 움직임 (24 m)
    out = _unstick_run(seq)
    off = [i for i, a in enumerate(out) if a is False]
    on = [i for i, a in enumerate(out) if a is True]
    assert len(off) == 1 and 39 <= off[0] <= 41           # 4 s 뒤 한 번만 끔
    assert len(on) == 1 and on[0] > off[0]                # 20 m 움직이면 다시 켬


def test_unstick_never_when_supervisor_or_judge_holds():
    seq = [(t * 0.1, (0.0, 0.0, 0.0, 0.0), True, False) for t in range(200)]          # 감시/판단 정지 이유 있음
    assert all(a is None for a in _unstick_run(seq))


def test_unstick_never_without_wall_or_while_moving():
    seq = [(t * 0.1, (0.0, 0.0, 0.0, 0.0), False, True) for t in range(200)]
    seq += [(20 + t * 0.1, (t * 0.1, 0.0, 0.0, 1.0), True, True) for t in range(200)]
    assert all(a is None for a in _unstick_run(seq))


def test_unstick_restores_after_timeout_even_if_not_moving():
    seq = [(t * 0.1, (0.0, 0.0, 0.0, 0.0), True, True) for t in range(700)]
    out = _unstick_run(seq)
    assert out.count(False) >= 1 and out.count(True) >= 1
    assert out.index(True) > out.index(False)


# ---------------------------------------------------------------- 12/16t 접촉 잠금은 차체끼리 거리로
def test_clearance_beside_front_is_not_contact():
    # 셔틀 앞범퍼 옆(앞뒤 간격 0)을 옆 1.3 m 틈으로 같은 방향으로 지나가는 차: 앞뒤 gap 은 0 이어도 차체 거리는 1 m 넘음
    s = sv.Supervisor(stops={})
    o = car("side", FO + 2.25 - 0.3, 0.99 + 1.02 + 1.3, vx=1.7)
    d = s.step(0.0, (0.0, 0.0, 0.0, 0.8), straight(), [o])
    assert d.clr > sv.CFG["contact_gap"], d.clr


def test_clearance_in_lane_touching_is_contact():
    s = sv.Supervisor(stops={})
    o = car("front", FO + 2.25 + 0.2, 0.0)
    d = s.step(0.0, (0.0, 0.0, 0.0, 0.8), straight(), [o])
    assert d.obj == "front" and max(d.gap, d.clr) <= sv.CFG["contact_gap"]


def test_no_hold_from_passing_car_during_debounce():
    # 12/16 22시 정문: 다른 물체 BRAKE 가 디바운스로 남은 사이 옆으로 지나가는 차(ONCOMING, gap 0) -> HOLD 켜지면 안 됨
    s = sv.Supervisor(cfg=dict(bypass=0), stops={})      # 실제는 카메라 단독 보행자(우회 대상 아님)의 BRAKE
    far = sv.Obj(id="p", x=FO + 0.4 + 6.5, y=0.0, r=0.4, cls="pedestrian")      # 처음엔 앞 6.5 m 에 사람 (BRAKE, HOLD 거리 밖)
    out = []
    t = 0.0
    for k in range(40):
        objs = [far] if t < 1.0 else []
        objs.append(car("onc", 6.0 - 6.0 * t, 8.0, vx=-6.0, yaw=math.pi))     # 옆 8 m 로 마주 지나감
        d = s.step(t, (0.0, 0.0, 0.0, 0.0), straight(), objs)
        out.append((round(t, 1), d.tier, d.obj, s.hold, (s.hold_ref or (0, 0, None))[2]))
        t += DT
    assert not any(ref == "onc" for *_, ref in out), [r for r in out if r[3]][:3]   # 지나가는 차로 HOLD 를 걸지 않음
    assert s.hold_gap > sv.CFG["vanish_gap"]                                       # 'vanished at bumper' 잠금 조건 아님
