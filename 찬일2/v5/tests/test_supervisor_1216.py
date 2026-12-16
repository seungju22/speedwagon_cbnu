"""[sungju 12/16r] 찬일 docs/issues/1216_control 보고의 A·B·C 를 CARLA 없이 재현 (값은 보고서 그대로)

A: 서 있는 차 앞에서 HOLD 가 궤적 변화로 풀려 다시 출발 -> 궤적이 바뀌어도 HOLD 유지
B: 옆 차로로 마주 오며 지나가는 차 (인지 속도 0, 위치만 서쪽으로 4.5 m/s) -> EMERGENCY 없음, 많아야 CAUTION
C: B 와 같은데 옆 간격 1.8 m (실제로 겹침) -> BRAKE 이상
"""
import math

from shuttle.control_loop import sv

DT = 0.1
CAR = dict(hl=2.25, wd=0.95)          # 4.5 x 1.9 m


def car(x, y, yaw_deg, oid="car1"):
    return sv.Obj(id=oid, x=x, y=y, vx=0.0, vy=0.0, r=2.25, cls="car", yaw=math.radians(yaw_deg), **CAR)


def line(x, y, yaw_deg, length, step=1.0):
    h = math.radians(yaw_deg)
    return [(x + k * step * math.cos(h), y + k * step * math.sin(h)) for k in range(int(length / step) + 1)]


# ---------------------------------------------------------------- A
EGO_A = (214.7, 581.8, math.radians(-118.0), 0.0)
CAR_A = (215.2, 573.1)


def path_through_car():
    """HOLD 걸 때 궤적: 앞으로 3 m 가다가 왼쪽으로 굽어 차 자리를 지나감"""
    x, y, h, _ = EGO_A
    p1 = (x + 3 * math.cos(h), y + 3 * math.sin(h))
    hd = math.atan2(CAR_A[1] - p1[1], CAR_A[0] - p1[0])
    pts = [(x, y), p1]
    pts += [(p1[0] + k * math.cos(hd), p1[1] + k * math.sin(hd)) for k in range(1, 20)]
    return sv.Path(pts)


def run_a(paths, objs_fn, secs):
    s = sv.Supervisor(stops={})
    t, out = 0.0, []
    for k in range(int(secs / DT)):
        p = paths(t)
        d = s.step(t, EGO_A, p, objs_fn(t))
        out.append((round(t, 1), d.tier, d.cap, s.hold, d.reason))
        t += DT
    return s, out


def test_a_hold_kept_when_path_ends_before_car():
    short = sv.Path(line(EGO_A[0], EGO_A[1], -118.0, 2.0, 0.5))           # Autoware 가 서면서 궤적이 짧아진 경우
    s, out = run_a(lambda t: path_through_car() if t < 1.0 else short,
                   lambda t: [car(*CAR_A, 80.0)], 8.0)
    on = [r for r in out if r[3]]
    assert on and on[0][0] <= 0.3                    # HOLD 걸림
    after = [r for r in out if r[0] >= 1.0]
    assert all(r[3] for r in after), after[-1]      # 궤적이 바뀌어도 HOLD 유지
    assert all(r[2] == 0.0 for r in after)
    assert any("HOLD_KEEP" in r[4] for r in after)


def test_a_hold_kept_when_path_bends_close_past_car():
    # 궤적이 차를 비켜 가지만 옆 틈 0.5 m 뿐 (hold_pass_gap 1.0 보다 좁음) -> 유지
    x, y, h, _ = EGO_A
    side = (-math.sin(h), math.cos(h))               # 왼쪽 단위 벡터
    # 차 중심에서 오른쪽으로 (차 반폭 0.95 + 셔틀 반폭 1.0 + 0.5) 떨어진 점을 지나는 직선
    off = 0.95 + 1.0 + 0.5
    cx, cy = CAR_A[0] - off * side[0], CAR_A[1] - off * side[1]
    pts = [(x, y)] + [(cx + k * math.cos(h), cy + k * math.sin(h)) for k in range(-6, 15)]
    bypass = sv.Path(pts)
    s, out = run_a(lambda t: path_through_car() if t < 1.0 else bypass,
                   lambda t: [car(*CAR_A, -118.0 + 180.0)], 6.0)
    assert all(r[3] for r in out if r[0] >= 0.3)


def test_a_hold_released_when_car_drives_away():
    def objs(t):
        if t < 2.0:
            return [car(*CAR_A, 80.0)]
        return [car(CAR_A[0] + 0.0, CAR_A[1] + 4.5 * (t - 2.0) * -1.0, 80.0)] if t < 3.0 else []
    s, out = run_a(lambda t: path_through_car(), objs, 8.0)
    assert any(r[3] for r in out)
    assert not out[-1][3]                            # 차가 떠나면 풀림
    off_t = next(r[0] for r in out if r[0] > 2.0 and not r[3])
    assert off_t >= 3.0 + 1.4                        # 비고 나서 1.5 s 뒤에야 풀림


def test_a_hold_released_when_new_path_really_avoids():
    # 새 궤적이 차 옆을 2 m 이상 틈으로 지나가면(진짜 우회) 1.5 s 뒤 풀림 -> 영원히 서 있지는 않음
    x, y, h, _ = EGO_A
    side = (-math.sin(h), math.cos(h))
    off = 0.95 + 1.0 + 2.2
    cx, cy = CAR_A[0] - off * side[0], CAR_A[1] - off * side[1]
    pts = [(x, y)] + [(cx + k * math.cos(h), cy + k * math.sin(h)) for k in range(-6, 15)]
    wide = sv.Path(pts)
    s, out = run_a(lambda t: path_through_car() if t < 1.0 else wide,
                   lambda t: [car(*CAR_A, -118.0 + 180.0)], 6.0)
    assert any(r[3] for r in out)
    assert not out[-1][3]


# ---------------------------------------------------------------- B / C
def run_bc(lat_gap, secs=6.0, warm=2.0):
    """셔틀 (280.5, 374.9) 동쪽 12 km/h 직진, 차는 t=0 에 (290.0, 374.9+lat) 방향 180°, 서쪽 4.5 m/s (위치만).
    인지 속도는 0 -> 노드처럼 VelEst 를 거침. warm 초 전부터 시작해 t=0 에 보고서 자리를 지나게 함"""
    s = sv.Supervisor(stops={})
    ve = sv.VelEst()
    v = 12 / 3.6
    ex = 280.5 - v * warm
    t = -warm
    path = sv.Path(line(ex - 5, 374.9, 0.0, 80.0))
    tiers = []
    while t < secs:
        cx = 290.0 - 4.5 * t
        objs = [car(cx, 374.9 + lat_gap, 180.0)]
        ve.update(objs, t)
        d = s.step(t, (ex, 374.9, 0.0, v), path, objs)
        tiers.append((round(t, 1), d.tier, round(v * 3.6, 1), d.reason))
        v = max(min(12 / 3.6, d.cap), v - 4.0 * DT, 0.0) if d.cap < v else min(12 / 3.6, v + 1.0 * DT)
        ex += v * DT
        t += DT
    return tiers


def test_b_oncoming_adjacent_lane_no_emergency():
    tiers = run_bc(377.0 - 374.9)
    assert max(r[1] for r in tiers) <= 1, [r for r in tiers if r[1] > 1][:3]
    assert any("ONCOMING" in r[3] for r in tiers)
    assert min(r[2] for r in tiers) > 5.0            # 서지 않고 지나감


def test_c_oncoming_overlapping_still_brakes():
    tiers = run_bc(1.8)
    assert max(r[1] for r in tiers) >= 2


def test_velest_gt_sparse_messages():
    # 메시지가 띄엄띄엄(0.3 s) 와도, 같은 id 면 속도가 맞춰짐
    ve = sv.VelEst()
    o = None
    for k in range(8):
        o = car(300.0 - 4.5 * 0.3 * k, 377.0, 180.0)
        ve.update([o], 0.3 * k)
    assert o.vx < -3.5 and abs(o.vy) < 0.5


def test_near_box_catches_object_beyond_short_path():
    # 궤적이 2 m 에서 끝나고 차가 바로 앞 4 m (범퍼 기준) -> 궤적과 상관없이 BRAKE 이상
    s = sv.Supervisor(stops={})
    ego = (100.0, 100.0, 0.0, 2.0)
    path = sv.Path([(100.0, 100.0), (102.0, 100.0)])
    s.c["path_ext"] = 0.0                            # 늘리기 없이도 앞 상자가 잡는지
    d = s.step(0.0, ego, path, [car(100.0 + 4.676 + 4.0 + 2.25, 100.3, 0.0)])
    assert d.tier >= 2
