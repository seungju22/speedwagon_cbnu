#!/usr/bin/env python3
"""safety_supervisor.py - 셔틀 안전 감시/속도 제어 노드 (Autoware planning_simulator용, CARLA 이식 전제)

[통합판] 성주/v2/nodes/safety_supervisor.py (12/13) 에 판단(찬일2/v5)과 붙이는 부분만 더함. 바꾼 곳은 "[통합]" 표시.
  - 속도 제한을 내보내는 노드를 이것 하나로 함: 성주 shuttle_node 의 속도 정책(15 km/h, 정류장 30 m 8 km/h,
    3 m 2 km/h)을 여기로 옮기고 안전 감시 제한과 낮은 쪽을 보냄. (둘이 같은 토픽에 따로 보내면 나중 것이 덮어씀)
  - 판단 상태 /shuttle/judgement/state 를 받아 정류장 접근 감속의 목표와 탑승 여부로 씀 (성주 노드의 정류장 3곳 대신)
  - 판단 정지 요청 /shuttle/judgement/hold 를 받으면 속도 0 + 서면 정지 유지(게이트 비상정지), 자율주행은 그대로
  - 판단에 상태를 /shuttle/safety/state (JSON, 5 Hz) 로 보냄. 원래 글자 상태 /safety_supervisor/status 도 그대로 보냄
  - 스프린터 크기: front_offset 3.8 -> 4.676 (축거 3.661 + 앞 오버행 1.015, 규민 s75_vehicle_info_sprinter)
  - 경로 계획 토픽: 1.9.0 컨테이너 /planning/scenario_planning/trajectory 와 소스 빌드 /planning/trajectory 둘 다 받음
  - 도착 기록용 정류장: 판단 노선 파일(동결 판 v33k 6곳)에서 읽음

하는 일 (모두 이 파일에서 직접 계산한다):
  1. 객체 감시      : 인식 결과(PredictedObjects)를 받아 내 경로 위 충돌 예상 시간(TTC)을 계산하고
                      CRUISE / CAUTION / BRAKE / EMERGENCY 4단계로 감속·정지를 결정한다.
                      보행자가 경로 옆에서 다가오는 경우도 속도를 외삽해 미리 감속한다.
  2. 급제동        : EMERGENCY 에서는 속도 제한 0 + 게이트 비상정지 서비스를 호출한다.
  3. 커브 속도 제한 : 경로 곡률로 횡가속도 한계에서 허용 속도를 구하고, 앞쪽 커브에 맞춰 미리 줄인다.
  4. 정류장 접근    : 경로 끝(목표)까지 남은 거리로 부드러운 정지 속도 곡선을 만든다.
  5. 도착 기록      : 멈췄을 때 가장 가까운 정류장과의 거리, 종/횡 오차를 기록한다.
  6. 와치독        : 위치 정보가 끊기면 정지. 경로 정보가 없으면 직진 회랑으로 대체.
  7. 정차 고착 감지 : 가야 하는데 오래 서 있으면 경고.
  8. 기록          : ~/sv_logs/<시각>/ 에 tick.csv(10Hz), events.csv 저장.
  9. 시험 도구      : 가상 보행자 주입(inject), 감시 on/off(enable), 파라미터 변경(set).

속도 제한은 /planning/scenario_planning/max_velocity 로 sender="safety_supervisor" 로 보낸다.
(shuttle_node 와 sender 가 다르므로 셔틀 노드의 정책과는 별개로 더 낮은 쪽이 적용되는지 반드시 확인할 것)

CARLA 로 옮길 때 바꾸는 곳: ROS 연결부(아래 SupervisorNode)의 입력 토픽/출력 방식뿐이다.
판단 로직(Path, Supervisor)은 ROS 에 의존하지 않는다.

명령 (토픽 /safety_supervisor/cmd, std_msgs/String):
  enable on|off                   감시 켜기/끄기(끄면 판단과 로그만 하고 제한은 내보내지 않음)
  inject cross S LAT [SPEED]      경로 S m 앞, 옆 LAT m(왼쪽 +)에 보행자 생성, 경로 쪽으로 SPEED km/h(기본 5)로 횡단
  inject static S [LAT]           경로 S m 앞에 정지 장애물
  inject walk S LAT VLON          경로 S m 앞에서 경로를 따라 VLON km/h 로 걷는 보행자(음수면 마주 오기)
  inject clear                    가상 객체 전부 제거
  set KEY VALUE                   파라미터 변경 (예: set a_lat 1.2)
  status                          현재 상태 한 줄 출력
  params                          파라미터 출력
"""
import bisect
import csv
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field

# ======================================================================
# 설정값 (set KEY VALUE 로 실행 중 변경 가능)
# ======================================================================
CFG = dict(
    half_width=1.0,       # 차량 반폭(m) (sample_vehicle 폭 1.896 -> 0.95)
    margin=0.5,           # 회랑 여유(m)
    front_offset=4.676,   # base_link(뒤차축) -> 앞범퍼 거리(m). [통합] 스프린터 3.661 + 1.015 (성주 원본 3.8)
    standoff=3.0,         # 객체 앞에서 서야 하는 여유 거리(m)
    t_caution=4.5, t_brake=2.5, t_emerg=1.2,   # TTC 단계 경계(s)
    a_comf=1.5, a_brake=2.5, a_emerg_req=3.5,  # 감속도(m/s^2)
    caution_kmh=10.0,     # CAUTION 단계 속도 상한
    horizon=6.0,          # 보행자 이동 예측 구간(s)
    v_floor=1.5,          # 비상 판단용 TTC 최소 속도(m/s)
    v_plan=4.0,           # 감속/주의 판단용 TTC 최소 속도(m/s): 천천히 가도 단계가 풀려 떨리는 것을 막는다
    deb_s=0.8,            # 단계 하향 전 유지 시간(s)
    a_lat=1.5,            # 커브 횡가속도 한계(m/s^2)
    curve_look=40.0,      # 커브 앞서보기 거리(m)
    curve_min_kmh=5.0,    # 커브 최저 속도
    approach=1,           # 1이면 경로 끝 접근 곡선 사용
    a_stop=0.8,           # 정류장 접근 감속도
    creep_kmh=2.0,        # 도착 직전 기어가기 속도
    free_kmh=40.0,        # 제한 해제 판정
    odom_timeout=0.5,     # 위치 끊김 허용(s)
    stall_s=15.0,         # 고착 경고 시간
    stop_radius=15.0,     # 도착 기록용 정류장 탐색 반경(m)
    use_gate_estop=1,     # EMERGENCY 때 게이트 비상정지 서비스 사용
    # [통합] 앞에서 같은 방향으로 가는 물체(자전거·킥보드·차) 뒤따라가기 (12/15)
    follow=1,             # 1이면 앞 물체의 실시간 속도로 간격을 두고 따라감 (0이면 원래대로 정지 곡선만)
    follow_min_v=0.8,     # 이보다 빠르게 같은 방향으로 가야 '앞에서 가는 물체'로 봄 (m/s, 걷는 사람 0.8~1.4 는 제외하려면 올림)
    follow_headway=1.5,   # 원하는 간격 = standoff + headway x 앞 물체 속도 (s)
    follow_gain=0.4,      # 간격 차이 -> 속도 보정 (1/s)
    follow_a=1.0,         # 앞 물체가 이 감속도로 서도 부딪히지 않게 남길 거리 계산용 (m/s^2)
    # [sungju 12/16r] 찬일 1216_control 보고 A·B
    path_ext=15.0,        # 궤적 끝 너머를 끝 방향 직선으로 이만큼 늘려서 봄 (궤적이 짧아져도 앞 물체를 놓치지 않게)
    near_box=1,           # 궤적과 상관없이 앞범퍼 앞 near_len m, 옆 half_width+margin 상자 안 물체는 정지 대상
    near_len=6.0,
    oncoming=1,           # 맞은편 차로로 마주 오는(또는 마주 보고 선) 차: 옆 틈이 있으면 CAUTION 만
    oncoming_v=1.0,       # 진행 방향 반대로 이보다 빠르면 마주 오는 물체 (m/s)
    oncoming_yaw_deg=150.0,  # 차 방향이 경로와 이만큼 이상 다르면 마주 보는 차 (속도 0 이어도)
    oncoming_gap=0.1,     # 마주 오는 차: 옆 틈(m, 차체끼리)이 이 이상이면 비켜 지나감
    oncoming_gap_static=0.3,  # 마주 보고 서 있는 차: 옆 틈 기준
    hold_v=0.5,           # 이 속도 아래에서 정지 유지(HOLD) 시작 (m/s)
    hold_keep_r=1.0,      # HOLD 건 물체가 이 안에 그대로 있으면 궤적이 바뀌어도 HOLD 유지 (m)
    hold_pass_gap=1.0,    # ... 단, 새 궤적이 그 물체 옆을 이 틈 이상으로 지나가면 풀어도 됨 (m)
    hold_clear_s=1.5,     # HOLD 해제는 막는 것이 이만큼 연속으로 없을 때만 (s)
    contact_gap=1.0,      # 움직이는 중 이 간격 안에서 EMERGENCY/HOLD -> 접촉 의심 잠금 (원래 0.5)
    vanish_gap=0.4,       # HOLD 중 범퍼 앞 이 간격 안 물체가 사라지면 접촉 의심
    relatch_s=3.0,        # HOLD 해제 뒤 이 시간 안에 같은 자리 물체로 EMERGENCY -> 접촉 의심 잠금
    # 12/16t 막힘 풀기: 급한 꺾임(유턴 등) 바로 앞에서 선 뒤 Autoware path_optimizer 가 'outside drivable area' 정지점을
    # 셔틀 자리에 넣어 영영 못 떠나는 것(규민 handoff_planning 7·8절). 감시 쪽 정지 이유가 없을 때만 그 판정을 잠깐 끔
    unstick=1,
    unstick_after_s=4.0,  # 서 있고 감시 이유 없고 그 벽이 이만큼 이어지면 끔
    unstick_move_m=20.0,  # 끈 뒤 이만큼 움직이면 다시 켬
    unstick_max_s=60.0,   # ... 또는 이 시간이 지나면 다시 켬
    # 12/16t 우회: 차로를 막고 안 비키는 사람(자전거·모르는 물체) -> 멀리 서서 기다렸다가, 오래 걸리고 안전하고 공간이 있을 때만
    # Autoware side_shift 로 옆으로 옮겨 천천히 지나감. 안전하지 않거나 공간이 없으면 계속 기다림
    bypass=1,
    bypass_cls=("pedestrian", "bicycle", "unknown"),
    bypass_v=1.6,         # 이보다 느린 것만 (서 있거나 천천히 걷는 사람)
    bypass_stand=8.0,     # 막는 것 앞 이 거리(앞범퍼 기준)에서 서서 기다림 (비켜 갈 거리를 남김)
    bypass_look_blk=25.0, # 이 안의 것만 '막는 것'으로 봄 (m, 앞범퍼 기준)
    bypass_wait_s=8.0,    # 이만큼 기다려도 그대로면 우회 판단
    bypass_retry_s=5.0,   # 안전하지 않거나 공간 없음 -> 이 간격으로 다시 판단
    bypass_gap=1.0,       # 지나갈 때 차체끼리 옆 틈 (m)
    bypass_max_off=3.2,   # 차로 가운데에서 이보다 많이 옮겨야 하면 '공간 없음'
    bypass_max_off_right=0.8,  # 오른쪽(길가 쪽)으로는 차로 안에서만 (사람이 차로 왼쪽에 치우쳐 섰을 때)
    bypass_look=50.0,     # 비킬 쪽 차로를 이만큼 앞까지 봄 (마주 오는 것)
    bypass_clear_len=25.0,  # 비킬 쪽에 서 있는 다른 물체를 이만큼 앞까지 봄
    bypass_kmh=12.0,      # 지나가는 속도 (맞은편 차로에 있는 시간을 줄임)
    bypass_onc_v=5.6,     # 맞은편 차 최대 속도 가정 (m/s, 교내 20 km/h). 지나가는 동안 이 속도로 와도 만나지 않을 만큼 비어 있어야 우회
    bypass_shift_s=2.0,   # 옆으로 옮기고 돌아오는 데 더 드는 시간 (s)
    bypass_cam_range=75.0,  # 앞 카메라(YOLO)가 켜져 있으면 맞은편 차로를 이 거리까지 확인했다고 봄 (차가 안 보이면)
    bypass_obj_range=35.0,  # 카메라가 꺼져 있으면 인지(정답 객체 차 35 m)로 확인한 거리까지만 -> 사실상 우회 안 함
    bypass_cam_band=3.5,  # 카메라 차량이 비킬 자리에서 옆으로 이 안이면 맞은편 차로에 있는 것으로 봄 (m)
    bypass_verify_s=8.0,  # 옮기기 요청 뒤 이 안에 Autoware 가 물체를 띄우는 경로를 내야 함 (못 내면 공간 없음으로 보고 다시 대기)
)
VEH = ("car", "bus", "truck", "motorcycle")
TIERS = ["CRUISE", "CAUTION", "BRAKE", "EMERGENCY"]

# [통합] 성주 shuttle_node 의 속도 정책 (km/h). 판단 상태를 보고 정함
POLICY = dict(
    cruise_kmh=15.0,      # 빈 차 (성주 CRUISE_KMH)
    passenger_kmh=15.0,   # 사람이 타 있을 가능성 (판단 onboard_likely). 12/14 팀 결정: 탑승해도 감속 안 함 (성주 v2 코드의 PASSENGER_KMH 10 은 안 씀)
    approach_m=30.0, approach_kmh=8.0,    # 목표 정류장 30 m 안 (성주 APPROACH_M/KMH)
    creep_m=3.0, creep_kmh=2.0,           # 직전 (중간발표 약속)
    approach_after_m=40.0,                # 출발하고 이만큼 달린 뒤부터 접근 감속 (한 바퀴 돌아 같은 정류장으로 갈 때 출발 직후 기어가지 않게)
    approach_yaw_deg=60.0,                # 목표 방향과 차 방향 차이가 이 안일 때만 (맞은편 차로의 같은 자리 지날 때 제외)
    judge_timeout=2.0,                    # 판단 상태가 이만큼 안 오면 빈 차 속도로
)

# shuttle_node.py 와 같은 정류장 (도착 오차 기록용). [통합] 판단 노선 파일이 있으면 load_route_stops() 로 바꿈
STOPS = {
    "library":    (572.721, 566.217, 2.6688),
    "front_gate": (379.257, 886.011, 2.5165),
    "back_gate":  (959.052, 289.852, -0.6480),
}


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def load_route_stops():
    """[통합] 판단(찬일2/v5) 노선 파일의 정류장 -> {이름: (x, y, yaw)}. 못 읽으면 None"""
    try:
        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        sys.path.insert(0, here)
        from shuttle.stops import Route
        r = Route()
        return {r.locations[k]["platform"]: (r.locations[k]["goal"][0], r.locations[k]["goal"][1],
                                            2.0 * math.atan2(r.locations[k]["goal"][2], r.locations[k]["goal"][3]))
                for k in r.order}
    except Exception:
        return None


def policy_cap(judge, ego, now, judge_t, p=POLICY):
    """[통합] 운행 속도 정책 (ROS 없이 시험할 수 있게 따로 둠).
    judge = /shuttle/judgement/state JSON (dict) 또는 None, ego = (x, y, yaw, v). 돌려줌 (km/h, 이유)"""
    if judge is None or now - judge_t > p["judge_timeout"]:
        return p["cruise_kmh"], "판단 상태 없음"
    kmh, why = p["cruise_kmh"], "빈 차"
    if judge.get("onboard_likely"):
        kmh, why = p["passenger_kmh"], "탑승"
    g = judge.get("goal")
    if g and judge.get("state") in ("MOVING", "STARTING") and g.get("leg_m", 1e9) >= p["approach_after_m"]:
        d = math.hypot(g["x"] - ego[0], g["y"] - ego[1])
        gyaw = 2.0 * math.atan2(g.get("qz", 0.0), g.get("qw", 1.0))
        if abs(math.degrees(wrap(gyaw - ego[2]))) <= p["approach_yaw_deg"]:
            if d < p["creep_m"]:
                kmh, why = min(kmh, p["creep_kmh"]), f"정류장 직전 {d:.1f}m"
            elif d < p["approach_m"]:
                kmh, why = min(kmh, p["approach_kmh"]), f"정류장 접근 {d:.0f}m"
    return kmh, why


class JudgeHold:
    """[통합] 판단 정지 요청 (유턴 맞은편 차 등). 속도 0 으로 세우고, 서면 정지를 붙잡아 둠(기어가기 방지)"""

    def __init__(self):
        self.on, self.reason, self.latched = False, "", False

    def set(self, on, reason=""):
        self.on, self.reason = bool(on), reason or ""
        if not self.on:
            self.latched = False

    def cap(self, v):
        """(km/h 또는 None, 게이트 정지 필요?)"""
        if not self.on:
            return None, False
        if v < 0.5:
            self.latched = True
        return 0.0, self.latched


def safety_state(d, sv_hold, judge_hold, enabled):
    """[통합] 판단에 보낼 상태 (INTERFACE.md). HOLD 는 안전 감시 정지 유지 또는 판단 요청"""
    if judge_hold.on:
        return {"state": "HOLD", "reason": f"판단 요청: {judge_hold.reason}"}
    if not enabled:
        return {"state": "CRUISE", "reason": "감시 OFF"}
    if sv_hold:
        return {"state": "HOLD", "reason": d.reason.split(" | ")[0] if d.reason else "장애물"}
    st = TIERS[d.tier]
    return {"state": st, "reason": d.reason.split(" | ")[0] if d.tier else ""}


# ======================================================================
# 핵심 로직 (ROS 비의존)
# ======================================================================
@dataclass
class Obj:
    id: str
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    r: float = 0.4
    cls: str = "pedestrian"
    src: str = "real"
    yaw: float = 0.0        # 물체 방향(rad). 직사각형 판정에 사용
    hl: float = -1.0        # 반길이(m). 음수면 원(r)으로 취급
    wd: float = -1.0        # 반폭(m)


class Path:
    """경로 폴리라인. s = 시작점부터의 누적 거리."""

    def __init__(self, pts):
        self.x, self.y, self.s = [], [], []
        for (x, y) in pts:
            if self.x and math.hypot(x - self.x[-1], y - self.y[-1]) < 0.05:
                continue
            self.s.append(0.0 if not self.x else self.s[-1] + math.hypot(x - self.x[-1], y - self.y[-1]))
            self.x.append(x)
            self.y.append(y)

    def ok(self):
        return len(self.x) >= 2

    @property
    def length(self):
        return self.s[-1] if self.s else 0.0

    def project(self, x, y):
        """(s, 부호있는 횡거리) 반환. 왼쪽이 +."""
        best, bs, bl = 1e30, 0.0, 0.0
        for i in range(len(self.x) - 1):
            ax, ay, bx, by = self.x[i], self.y[i], self.x[i + 1], self.y[i + 1]
            dx, dy = bx - ax, by - ay
            l2 = dx * dx + dy * dy
            t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2))
            px, py = ax + t * dx, ay + t * dy
            d2 = (x - px) ** 2 + (y - py) ** 2
            if d2 < best:
                sgn = dx * (y - ay) - dy * (x - ax)
                best, bs = d2, self.s[i] + t * math.sqrt(l2)
                bl = math.copysign(math.sqrt(d2), sgn)
        return bs, bl

    def extended(self, L):
        """[sungju 12/16r] 끝 방향으로 L m 직선을 붙인 새 경로 (궤적이 물체 앞에서 끝나도 물체가 회랑 밖으로 빠지지 않게)"""
        if L <= 0 or not self.ok():
            return self
        h = math.atan2(self.y[-1] - self.y[-2], self.x[-1] - self.x[-2])
        return Path(list(zip(self.x, self.y)) + [(self.x[-1] + L * math.cos(h), self.y[-1] + L * math.sin(h))])

    def at(self, s):
        """s 위치의 (x, y, 진행방향 heading)."""
        s = max(0.0, min(self.length, s))
        i = min(max(bisect.bisect_right(self.s, s) - 1, 0), len(self.x) - 2)
        seg = self.s[i + 1] - self.s[i]
        t = 0.0 if seg < 1e-9 else (s - self.s[i]) / seg
        x = self.x[i] + t * (self.x[i + 1] - self.x[i])
        y = self.y[i] + t * (self.y[i + 1] - self.y[i])
        return x, y, math.atan2(self.y[i + 1] - self.y[i], self.x[i + 1] - self.x[i])

    def curvature_cap(self, s_e, a_lat, a_comf, look, vmin):
        """앞쪽 커브를 보고 지금 허용되는 최대 속도(m/s). 커브 진입 전에 미리 줄이도록 감속 곡선을 합친다."""
        cap = 1e9
        step = 1.0
        k = 0
        while k * step <= look and s_e + k * step <= self.length:
            s = s_e + k * step
            if s - 2.0 < 0 or s + 2.0 > self.length:
                k += 1
                continue
            x0, y0, _ = self.at(s - 2.0)
            x1, y1, _ = self.at(s)
            x2, y2, _ = self.at(s + 2.0)
            a = math.hypot(x1 - x0, y1 - y0)
            b = math.hypot(x2 - x1, y2 - y1)
            c = math.hypot(x2 - x0, y2 - y0)
            area2 = abs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0))  # 2*면적
            kappa = 2.0 * area2 / max(a * b * c, 1e-9)
            v_i = max(math.sqrt(a_lat / max(kappa, 1e-4)), vmin)
            cap = min(cap, math.sqrt(v_i * v_i + 2.0 * a_comf * k * step))
            k += 1
        return cap


@dataclass
class Decision:
    tier: int = 0
    cap: float = 1e9          # m/s
    reason: str = ""
    ttc: float = float("inf")
    gap: float = float("inf")
    obj: str = ""
    curve_cap: float = 1e9
    end_cap: float = 1e9
    s_e: float = 0.0
    n_obj: int = 0
    hard: bool = False        # 진짜 급제동이 필요한 상황(게이트 비상정지 대상)
    plen: float = 0.0         # [sungju 12/16r] 궤적 길이(늘리기 전)
    so: float = float("nan")  # 가장 위험한 물체의 궤적 투영 s - s_e
    lo: float = float("nan")  # ... 횡거리 (왼쪽 +)
    clr: float = float("inf") # 12/16t 가장 위험한 물체와 차체끼리 거리 어림 (앞뒤·옆 중 큰 것). 접촉 잠금용


class Supervisor:
    def __init__(self, cfg=None, stops=None):
        self.c = dict(CFG)
        if cfg:
            self.c.update(cfg)
        self.stops = stops if stops is not None else STOPS
        self._hard = False
        self.last = Decision()
        self.tier_t = 0.0
        self.moved = False
        self.still_since = None
        self.stall_warned = False
        self.events = []
        # [sungju 12/16r] 정지 유지(HOLD) 상태는 여기서 관리 (노드·가짜 시뮬이 같은 규칙을 씀)
        self.enabled = True
        self.hold = False
        self.hold_ref = None      # (x, y, id): HOLD 걸 때 그 물체 자리
        self.hold_gap = 1e9
        self.hold_clear_t = None
        self.hold_off = None      # (시각, x, y): 마지막 HOLD 해제
        self.hold_events = []     # (kind, text) -> 노드가 events.csv 에 씀
        self.byp = Bypass(self.c)  # 12/16t 우회
        self.byp_out = dict(off=None, cap=None, stand=None)

    # ---------- 객체 평가 ----------
    def assess_objects(self, ego, path, objs):
        c = self.c
        x, y, yaw, v = ego
        s_e, _ = path.project(x, y)
        veff = max(v, c["v_floor"])        # 비상 판단용
        vpl = max(v, c["v_plan"])          # 주의/감속 판단용
        hw = c["half_width"] + c["margin"]
        # 이미 주의/감속 중이면 해제 경계를 30% 넓혀서, 감속으로 TTC 가 늘어나 단계가 풀렸다 다시 걸리는 떨림을 막는다
        hyst = 1.3 if self.last.tier >= 1 else 1.0
        t_caution, t_brake = c["t_caution"] * hyst, c["t_brake"] * (1.3 if self.last.tier >= 2 else 1.0)
        worst = (0, 1e9, float("inf"), float("inf"), "")   # tier, cap, ttc, gap, id
        self._hard = False
        self._onc = None
        self._follow = None                # [통합] 따라가는 물체 (id, 속도, 간격, 원하는 간격)
        cyw, syw = math.cos(yaw), math.sin(yaw)
        self._proj = {}
        self._clr = {}                     # 12/16t 물체별 차체끼리 거리 어림
        for o in objs:
            if math.hypot(o.x - x, o.y - y) > 80.0:
                continue
            so, lo = path.project(o.x, o.y)
            self._proj[o.id] = (so - s_e, lo)
            _, _, hd = path.at(so)
            vo_al = o.vx * math.cos(hd) + o.vy * math.sin(hd)
            cand = []   # (ttc_real, ttc_plan, gap)
            # (a) 지금 회랑 안에 있고 앞에 있음
            # 물체를 원이 아니라 직사각형으로 본다: 경로 방향 기준 옆/앞 반경 (우회로 비켜 갈 때 오탐 방지)
            if o.hl > 0 and o.wd > 0:
                dyaw = o.yaw - hd
                ext_lat = abs(math.sin(dyaw)) * o.hl + abs(math.cos(dyaw)) * o.wd
                ext_lon = abs(math.cos(dyaw)) * o.hl + abs(math.sin(dyaw)) * o.wd
            else:
                ext_lat = ext_lon = o.r
            # [sungju 12/16r] 차 기준(궤적과 상관없는) 앞/옆 거리와 반경
            dxe, dye = o.x - x, o.y - y
            e_lon, e_lat = dxe * cyw + dye * syw, -dxe * syw + dye * cyw
            if o.hl > 0 and o.wd > 0:
                dy2 = o.yaw - yaw
                e_ext_lat = abs(math.sin(dy2)) * o.hl + abs(math.cos(dy2)) * o.wd
                e_ext_lon = abs(math.cos(dy2)) * o.hl + abs(math.sin(dy2)) * o.wd
            else:
                e_ext_lat = e_ext_lon = o.r
            e_gap = e_lon - c["front_offset"] - e_ext_lon
            self._clr[o.id] = max(e_gap, abs(e_lat) - e_ext_lat - c["half_width"])   # 12/16t 옆으로 떨어져 있으면 앞뒤 gap 0 이어도 접촉 아님
            # [sungju 12/16r] B: 맞은편 차로로 마주 오는 차 / 마주 보고 선 차는 옆 틈이 있으면 지나감 (CAUTION 만)
            if c.get("oncoming", 1) and o.src != "cam" and so > s_e - 3.0:
                vlat = -o.vx * math.sin(hd) + o.vy * math.cos(hd)
                moving_on = vo_al < -c["oncoming_v"] and abs(vlat) < 0.5 * abs(vo_al)
                facing = (o.cls in VEH and o.hl >= 1.0 and math.hypot(o.vx, o.vy) < 0.5
                          and abs(wrap(o.yaw - hd)) > math.radians(c["oncoming_yaw_deg"]))
                if moving_on or facing:
                    clr = abs(lo) - ext_lat
                    if -1.0 < e_gap < 5.0:            # 가까우면 차 기준 옆 거리도 봄 (셔틀이 궤적에서 옆으로 벗어나 있을 때)
                        clr = min(clr, abs(e_lat) - e_ext_lat)
                    clr -= c["half_width"]
                    if clr >= (c["oncoming_gap"] if moving_on else c["oncoming_gap_static"]):
                        g0 = max(so - s_e - c["front_offset"] - ext_lon, 0.0)
                        if g0 < 30.0 and (worst[0] < 1 or (worst[0] == 1 and c["caution_kmh"] / 3.6 < worst[1])):
                            worst = (1, c["caution_kmh"] / 3.6, float("inf"), g0, o.id)
                            self._onc = (o.id, clr)
                        continue
            if abs(lo) - ext_lat <= hw and so > s_e:
                gap = so - s_e - c["front_offset"] - ext_lon
                cand.append((gap / max(veff - vo_al, 0.1), gap / max(vpl - vo_al, 0.1), gap, True))
            # [sungju 12/16r] A: 궤적과 상관없는 가까운 앞 상자 (궤적이 바뀌거나 짧아져도 바로 앞 물체는 정지 대상)
            elif (c.get("near_box", 1) and o.src != "cam" and -0.5 < e_gap <= c["near_len"] and abs(e_lat) - e_ext_lat <= hw
                  and o.id not in self.byp.skip()):   # 12/16t 우회 중인 물체는 앞 상자에서 뺌 (옮겨진 경로로만 판단)
                vo_e = o.vx * cyw + o.vy * syw
                g = max(e_gap, 0.0)
                cand.append((g / max(veff - vo_e, 0.1), g / max(vpl - vo_e, 0.1), g, True))
            # (b) 움직이는 객체: 앞으로 horizon 안에 내 앞범퍼 경로와 만나는가
            leading = bool(cand) and c.get("follow") and vo_al >= c["follow_min_v"]   # [통합] 앞에서 같은 방향: (a) 로만 판단
            if math.hypot(o.vx, o.vy) > 0.2 and not leading:
                t = 0.2
                while t <= c["horizon"]:
                    ex, ey, eh = path.at(s_e + c["front_offset"] + vpl * t)
                    px, py = o.x + o.vx * t - ex, o.y + o.vy * t - ey
                    if o.hl > 0 and o.wd > 0:   # 12/16t 차는 원(반경=반길이) 말고 직사각형: 옆으로 나란히 지나가는 차를 부딪힘으로 안 봄
                        hit = (abs(-px * math.sin(eh) + py * math.cos(eh)) < hw + ext_lat
                               and abs(px * math.cos(eh) + py * math.sin(eh)) < hw + ext_lon)
                    else:
                        hit = math.hypot(px, py) < hw + o.r
                    if hit:
                        cand.append((t * vpl / veff, t, vpl * t, False))
                        break
                    t += 0.2
            if o.src == "cam":
                cand = []         # [sungju 12/15e] camera-only position is rough: never brake on it, only slow down
            # [sungju 12/15] person (camera label) near the road ahead: slow down early even if not walking toward us
            if o.cls == "pedestrian" and getattr(o, "cam", False) and so > s_e and abs(lo) - ext_lat <= c.get("ped_zone", 4.0):
                g0 = so - s_e - c["front_offset"] - ext_lon
                if 0.0 < g0 <= c.get("ped_look", 25.0):
                    pcap = min(c.get("ped_kmh", 10.0) / 3.6, worst[1])
                    if worst[0] < 1 or (worst[0] == 1 and pcap < worst[1]):
                        worst = (1, pcap, float("inf"), g0, o.id)
                    # [sungju 12/15g] person inside the lane, or walking toward it: plan a gentle stop ped_stand before
                    vlat = -o.vx * math.sin(hd) + o.vy * math.cos(hd)
                    toward = lo * vlat < 0 and abs(vlat) > 0.3
                    # [sungju 12/15h] camera-only person already inside the lane also gets the gentle stop
                    if (o.src == "real" and (abs(lo) - ext_lat <= hw or (toward and abs(lo) - ext_lat <= c.get("ped_near", 3.0)))) \
                            or (o.src == "cam" and abs(lo) - ext_lat <= hw):
                        ps = c.get("ped_stand", 6.0)
                        scap = min(pcap, math.sqrt(2.0 * c.get("ped_a", 0.8) * max(g0 - ps, 0.0)))
                        geff = g0 - (ps - c["standoff"])
                        if worst[0] < 2 or (worst[0] == 2 and scap < worst[1]):
                            worst = (2, scap, float("inf"), geff, o.id)
            for ttc_r, ttc, gap, in_lane in cand:
                gap = max(gap, 0.0)
                stop_d = max(gap - c["standoff"], 0.0)
                a_req = v * v / (2.0 * max(stop_d, 0.1))
                # [통합] 같은 방향으로 가는 물체(자전거·킥보드·차) 뒤따라가기: 실시간 속도로 간격 두고 따라감 (12/15)
                # 원래 판단은 "앞 물체가 지금 선다"고 보고 v_plan(4 m/s) 바닥으로 TTC 를 재서, 천천히 가는 자전거 뒤에서는
                # BRAKE 로 떨어져 간격이 standoff 근처로 좁아짐 -> 상대 속도로 TTC 를 재고, 원하는 간격을 맞추는 속도로 따라감
                follow_case = c.get("follow") and in_lane and vo_al >= c["follow_min_v"]
                if follow_case:
                    ttc_rel = gap / max(v - vo_al, 0.1)
                    lead_stop = vo_al * vo_al / (2.0 * c["follow_a"])
                    safe = math.sqrt(2.0 * c["a_comf"] * max(gap - c["standoff"] + lead_stop, 0.0))
                    want = c["standoff"] + c["follow_headway"] * vo_al
                    if ttc_rel <= c["t_emerg"] or (gap < c["standoff"] * 0.6 and v > 0.3):
                        tier, cap = 3, 0.0
                        self._hard = True
                    elif ttc_rel <= t_brake or gap < c["standoff"]:
                        tier, cap = 2, min(safe, max(0.0, vo_al - 0.5))
                    else:
                        tier = 1 if gap < want + 5.0 else 0
                        cap = min(safe, max(0.0, vo_al + c["follow_gain"] * (gap - want)))
                    self._follow = (o.id, vo_al, gap, want)
                elif ttc_r <= c["t_emerg"] or a_req > c["a_emerg_req"] or (gap < c["standoff"] * 0.6 and v > 0.3):
                    tier, cap = 3, 0.0
                    if ttc_r <= c["t_emerg"] or (gap < c["standoff"] * 0.6 and v > 0.3):
                        self._hard = True
                elif ttc <= t_brake or a_req > c["a_brake"] * 0.8:
                    tier, cap = 2, min(math.sqrt(2.0 * c["a_comf"] * stop_d), c["caution_kmh"] / 3.6)  # 제어 지연을 감안해 a_brake 는 여유분으로만 남긴다
                elif ttc <= t_caution:
                    tier, cap = 1, min(c["caution_kmh"] / 3.6, math.sqrt(2.0 * c["a_comf"] * stop_d))
                else:
                    # 아직 멀다: 단계는 CRUISE 지만 편안한 정지 곡선은 항상 유지한다
                    # (그렇지 않으면 감속 -> TTC 증가 -> 해제 -> 재가속 의 떨림이 생긴다)
                    tier, cap = 0, math.sqrt(2.0 * c["a_comf"] * stop_d)
                if tier > worst[0] or (tier == worst[0] and cap < worst[1]):
                    worst = (tier, cap, ttc, gap, o.id)
        return worst, s_e

    # ---------- 한 번의 판단 ----------
    def step(self, now, ego, path, objs, odom_age=0.0):
        c = self.c
        x, y, yaw, v = ego
        d = Decision()
        reasons = []

        if odom_age > c["odom_timeout"]:
            d.tier, d.cap = 3, 0.0
            d.reason = "ODOM_TIMEOUT"
            self.last = d
            return d

        if path is None or not path.ok():
            # 경로가 없으면 현재 방향 직진 40 m 를 회랑으로 가정
            path = Path([(x, y), (x + 40 * math.cos(yaw), y + 40 * math.sin(yaw))])
            reasons.append("NO_PATH(직진 회랑 대체)")
            no_path = True
        else:
            no_path = False

        d.plen = path.length
        (tier, cap, ttc, gap, oid), s_e = self.assess_objects(ego, path.extended(c.get("path_ext", 0.0)), objs)
        d.so, d.lo = self._proj.get(oid, (float("nan"), float("nan")))
        d.clr = self._clr.get(oid, float("inf"))   # 12/16t
        # 12/16t 우회 (기다림 정지 / 옮겨지기 전 정지 / 지나가는 속도)
        bo = self.byp.step(now, ego, None if no_path else path, objs)
        self.byp_out = bo
        for ev in self.byp.events:
            self.hold_events.append(ev)
        self.byp.events.clear()
        if bo["stand"] is not None:
            st_t, st_cap, st_gap, st_id = bo["stand"]
            if st_t > tier or (st_t == tier and st_cap < cap):
                tier, cap, gap, oid, ttc = st_t, st_cap, st_gap, st_id, float("inf")
                d.so, d.lo = self._proj.get(st_id, (float("nan"), float("nan")))
                d.clr = self._clr.get(st_id, float("inf"))
        if bo["cap"] is not None:
            cap = min(cap, bo["cap"])
        if self.byp.st != "IDLE":
            reasons.append(f"BYPASS:{self.byp.st} {self.byp.tid}" + (f" ({self.byp.why})" if self.byp.why else ""))
        d.s_e, d.n_obj, d.ttc, d.gap, d.obj = s_e, len(objs), ttc, gap, oid
        d.tier, d.cap = tier, cap
        self._raw_tier = tier   # 12/16t 디바운스 전 tier (디바운스 때 d.obj/d.gap 은 다른 물체 것일 수 있음)
        d.hard = self._hard and tier == 3
        fo = getattr(self, "_follow", None)
        if tier > 0 or (fo and fo[0] == oid):
            if fo and fo[0] == oid:                # [통합] 따라가는 중이면 그렇게 적음 (판단 쪽 정지 이유·패널 표시)
                reasons.append(f"FOLLOW:{oid} v={fo[1] * 3.6:.0f}km/h gap={fo[2]:.1f}m want={fo[3]:.1f}m")
            else:
                reasons.append(f"{TIERS[tier]}:{oid} ttc={ttc:.1f}s gap={gap:.1f}m")

        if not no_path:
            d.curve_cap = path.curvature_cap(s_e, c["a_lat"], c["a_comf"], c["curve_look"], c["curve_min_kmh"] / 3.6)
            if d.curve_cap < d.cap and d.curve_cap < c["free_kmh"] / 3.6:
                reasons.append(f"CURVE cap={d.curve_cap * 3.6:.1f}km/h")
            d.cap = min(d.cap, d.curve_cap)
            if c["approach"]:
                d_end = max(path.length - s_e, 0.0)
                creep = c["creep_kmh"] / 3.6
                d.end_cap = 0.0 if d_end < 0.3 else max(math.sqrt(2.0 * c["a_stop"] * d_end), creep if d_end > 0.5 else 0.0)
                if d.end_cap < d.cap and d.end_cap < c["free_kmh"] / 3.6:
                    reasons.append(f"APPROACH end={d_end:.1f}m")
                d.cap = min(d.cap, d.end_cap)

        # 하향 디바운스: 단계가 내려갈 때 deb_s 동안 이전 판단 유지
        if d.tier >= self.last.tier:
            self.tier_t = now
        elif now - self.tier_t < c["deb_s"]:
            d.tier = self.last.tier
            d.cap = min(d.cap, self.last.cap) if self.last.cap < 1e8 else d.cap
            reasons.append("HOLD(해제 대기)")
        if self._onc and self._onc[0] == oid and tier == 1:
            reasons.append(f"ONCOMING:{oid} side={self._onc[1]:.2f}m")
        self._hold_update(now, ego, objs, None if no_path else path, d, reasons)
        d.reason = " | ".join(reasons)

        self._arrival_and_stall(now, ego, path, d, no_path)
        self.last = d
        return d

    # ---------- [sungju 12/16r] 정지 유지(HOLD) ----------
    def _held_obj_blocks(self, ego, objs, path):
        """HOLD 를 건 물체가 아직 그 자리(hold_keep_r 안)에 있고 새 궤적이 그 옆을 넉넉히 지나가지 않으면 (물체, 간격)"""
        c = self.c
        if self.hold_ref is None:
            return None
        hx, hy, _ = self.hold_ref
        best, bd = None, c["hold_keep_r"]
        for o in objs:
            dd = math.hypot(o.x - hx, o.y - hy)
            if dd <= bd:
                best, bd = o, dd
        if best is None:
            return None                          # 비켰음 / 사라짐
        x, y, yaw, _ = ego
        dxe, dye = best.x - x, best.y - y
        e_lon = dxe * math.cos(yaw) + dye * math.sin(yaw)
        ext = best.hl if best.hl > 0 else best.r
        e_gap = e_lon - c["front_offset"] - ext
        if e_gap < -1.0:
            return None                          # 이미 옆/뒤
        if path is not None and path.ok():
            s_e, _ = path.project(x, y)
            so, lo = path.project(best.x, best.y)
            _, _, hd = path.at(so)
            if best.hl > 0 and best.wd > 0:
                ext_lat = abs(math.sin(best.yaw - hd)) * best.hl + abs(math.cos(best.yaw - hd)) * best.wd
            else:
                ext_lat = best.r
            if s_e < so < path.length - 1.0 and abs(lo) - ext_lat - c["half_width"] >= c["hold_pass_gap"]:
                return None                      # 새 궤적이 물체 옆을 넉넉히 지나감 (진짜 우회)
        return best, max(e_gap, 0.0)

    def _hold_update(self, now, ego, objs, path, d, reasons):
        c = self.c
        v = ego[3]
        if not self.enabled:
            self.hold, self.hold_ref, self.hold_clear_t = False, None, None
            return
        if not self.hold:
            if getattr(self, "_raw_tier", d.tier) >= 2 and d.gap <= c["standoff"] + 1.5 and v < c["hold_v"]:   # 12/16t 켤 때도 디바운스 전 tier (디바운스 중 gap/obj 는 다른 물체 것)
                o = next((o for o in objs if o.id == d.obj), None)
                self.hold, self.hold_gap, self.hold_clear_t = True, d.gap, None
                self.hold_gap_on = d.gap   # 12/16s HOLD 켤 때 간격 기억 (HOLD_KEEP 이 0 m 로 덮지 않게)
                self.hold_ref = (o.x, o.y, o.id) if o is not None else None
                self.hold_events.append(("HOLD", f"ON {d.obj} gap={d.gap:.1f}m"))
            return
        blocking = getattr(self, "_raw_tier", d.tier) >= 2 and d.gap <= c["standoff"] + 4.0   # 12/16t
        keep = None if blocking else self._held_obj_blocks(ego, objs, path)
        if keep is not None:
            o, g = keep
            d.tier, d.cap, d.obj = max(d.tier, 2), 0.0, o.id
            d.gap = min(d.gap, max(g, getattr(self, "hold_gap_on", g)))   # 12/16s keep 은 HOLD ON 간격보다 작게 안 함
            reasons.insert(0, f"HOLD_KEEP:{o.id} gap={g:.1f}m (그 자리에 그대로 있음)")
        if blocking or keep is not None:
            self.hold_clear_t = None
            if blocking and (self.hold_ref is None or d.obj == self.hold_ref[2]):   # 12/16t HOLD 건 물체 간격만
                self.hold_gap = min(self.hold_gap, d.gap)   # 12/16s keep 일 때는 hold_gap 안 줄임 (비켜 가면 vanished 잠금 오발)
            return
        if self.hold_clear_t is None:
            self.hold_clear_t = now
        if now - self.hold_clear_t >= c["hold_clear_s"]:
            self.hold = False
            hx, hy = (self.hold_ref[0], self.hold_ref[1]) if self.hold_ref else (ego[0], ego[1])
            self.hold_off = (now, hx, hy)
            # 12/16t 비켜 간 물체(같은 id 가 아직 보임)는 '범퍼 앞에서 사라짐'이 아님
            self.hold_vanished = not (self.hold_ref and any(o.id == self.hold_ref[2] for o in objs))
            self.hold_ref, self.hold_clear_t = None, None
            self.hold_events.append(("HOLD", f"OFF 장애물이 {c['hold_clear_s']:.1f}s 동안 없음"))

    def release_hold(self):
        self.hold, self.hold_ref, self.hold_clear_t = False, None, None

    # ---------- 도착 기록 / 고착 감지 ----------
    def _arrival_and_stall(self, now, ego, path, d, no_path):
        c = self.c
        x, y, yaw, v = ego
        if v > 1.0:
            self.moved = True
        if v < 0.05:
            if self.still_since is None:
                self.still_since = now
            if self.moved and now - self.still_since > 1.0:
                name, dist = self.nearest_stop(x, y)
                if name and dist < c["stop_radius"]:
                    sx, sy, syaw = self.stops[name]
                    dx, dy = x - sx, y - sy
                    lon = dx * math.cos(syaw) + dy * math.sin(syaw)
                    lat = -dx * math.sin(syaw) + dy * math.cos(syaw)
                    self.events.append(dict(kind="ARRIVAL", stop=name, dist=round(dist, 2),
                                            lon_err=round(lon, 2), lat_err=round(lat, 2),
                                            yaw_err_deg=round(math.degrees(wrap(yaw - syaw)), 1)))
                    self.moved = False
            name, dist = self.nearest_stop(x, y)
            at_stop = name is not None and dist < c["stop_radius"]   # 정류장에서 승객을 기다리는 중이면 경고하지 않는다
            if d.tier != 0 or getattr(self, "free_since", None) is None:
                self.free_since = now
            if (now - self.free_since > c["stall_s"] and d.tier == 0 and not self.stall_warned
                    and not at_stop and not no_path and path.length - d.s_e > 5.0):
                self.events.append(dict(kind="STALL", msg=f"{c['stall_s']:.0f}s 이상 정지, 감시 원인 없음 - 다른 모듈/MRM 확인"))
                self.stall_warned = True
        else:
            self.still_since = None
            self.free_since = None
            self.stall_warned = False

    def nearest_stop(self, x, y):
        best, name = 1e18, None
        for k, (sx, sy, _) in self.stops.items():
            dd = math.hypot(x - sx, y - sy)
            if dd < best:
                best, name = dd, k
        return name, best


class Bypass:
    """12/16t 기다렸다가 안전할 때만 옆으로 비켜 지나가기. step() -> dict(off=옮김 요청 m 또는 None, cap=속도 상한 m/s 또는 None,
    stand=(tier, cap, gap, id) 또는 None). 상태: IDLE -> WAIT -> SHIFT(경로가 옆으로 옮겨지길 기다림) -> PASS -> IDLE"""

    def __init__(self, c):
        self.c = c
        self.events = []
        self.cam = dict(ok=False, veh=[], fwd=4.3)   # 노드가 채움: 앞 카메라 상태, 차량 (거리 m 또는 None=멀리, 방향 deg 왼쪽 +)
        self.reset()

    def _clear(self, ego, ref, objs, tid, off):
        """비킬 쪽(ref 기준 옆 off) 띠가 셔틀 앞으로 몇 m 까지 비어 있다고 확인했나 -> (거리, 이유)"""
        c = self.c
        s_e, _ = ref.project(ego[0], ego[1])
        band = c["half_width"] + c["bypass_gap"] + 0.5
        best, why = (c["bypass_cam_range"] if self.cam.get("ok") else c["bypass_obj_range"]), \
            ("카메라 확인 거리" if self.cam.get("ok") else "카메라 꺼짐, 인지 거리")
        for o in objs:
            if o.src == "cam" or o.id == tid:
                continue
            ds, lo, el, eo, hd = self._geom(o, ref, s_e)
            if ds > 0.0 and abs(lo - off) - el <= band and ds - eo < best:
                best, why = ds - eo, f"맞은편 차로 {o.id}"
        for d, b in self.cam.get("veh", []):
            dist = c["bypass_cam_range"] if d is None else d
            lat = dist * math.sin(math.radians(b))
            fwd = dist * math.cos(math.radians(b)) + self.cam.get("fwd", 4.3)
            if abs(lat - off) <= c["bypass_cam_band"] and fwd < best:
                best, why = fwd, f"카메라에 맞은편 차량 {fwd:.0f} m"
        return best, why

    def _needed(self, rem):
        """rem m 를 지나가는 동안 맞은편 차(가정 속도)가 와도 만나지 않을 거리"""
        c = self.c
        vp = c["bypass_kmh"] / 3.6
        return (c["bypass_onc_v"] + vp) * (rem / vp + c["bypass_shift_s"]) + 5.0

    def _pass_len(self, ds, eo):
        """셔틀 뒤끝이 물체를 3 m 지날 때까지 남은 거리 (ds: 물체 중심까지 base_link 기준)"""
        return max(ds + eo + 1.2 + 3.0, 0.0)

    def reset(self):
        self.st, self.tid, self.since, self.t, self.off, self.ref = "IDLE", None, None, 0.0, 0.0, None
        self.last_try, self.lost_t, self.why, self.start_xy = -1e9, None, "", None
        self.last_seen = None    # (시각, x, y, vx, vy): 지나가는 중 인지에서 잠깐 빠져도 위치를 추정

    def skip(self):
        return {self.tid} if self.st in ("SHIFT", "PASS") else set()

    def _ev(self, text):
        self.events.append(("BYPASS", text))

    def _geom(self, o, path, s_e):
        so, lo = path.project(o.x, o.y)
        _, _, hd = path.at(so)
        if o.hl > 0 and o.wd > 0:
            dy = o.yaw - hd
            el = abs(math.sin(dy)) * o.hl + abs(math.cos(dy)) * o.wd
            eo = abs(math.cos(dy)) * o.hl + abs(math.sin(dy)) * o.wd
        else:
            el = eo = o.r
        return so - s_e, lo, el, eo, hd

    def _blocker(self, ego, path, objs):
        c = self.c
        s_e, _ = path.project(ego[0], ego[1])
        hw = c["half_width"] + c["margin"]
        best = None
        for o in objs:
            if o.src == "cam" or o.cls not in c["bypass_cls"] or math.hypot(o.vx, o.vy) > c["bypass_v"]:
                continue
            ds, lo, el, eo, _ = self._geom(o, path, s_e)
            g = ds - c["front_offset"] - eo
            if -1.0 < g < c["bypass_look_blk"] and abs(lo) - el <= hw and (best is None or g < best[1]):
                best = (o, g, lo, el)
        return best

    def _unsafe(self, ego, ref, objs, tid, off):
        """비킬 쪽(ref 경로 기준 옆 off) 띠에 마주 오는 것·뒤에서 오는 것·서 있는 다른 것, 막는 것이 그쪽으로 움직임 -> 이유"""
        c = self.c
        s_e, _ = ref.project(ego[0], ego[1])
        band = c["half_width"] + c["bypass_gap"] + 0.5
        sgn = 1.0 if off >= 0 else -1.0
        for o in objs:
            if o.src == "cam":                     # 카메라 단독 위치는 거칠어 (우회 대상 자신이 다시 잡히기도 함) 판단에 안 씀
                continue
            ds, lo, el, eo, hd = self._geom(o, ref, s_e)
            if o.id == tid:
                if (-o.vx * math.sin(hd) + o.vy * math.cos(hd)) * sgn > 0.3:
                    return f"{o.id} 가 비킬 쪽으로 움직임"
                continue
            if ds < -15.0 or ds > c["bypass_look"] or abs(lo - off) - el > band:
                continue
            vo = o.vx * math.cos(hd) + o.vy * math.sin(hd)
            if vo < -0.3:
                return f"마주 오는 {o.id} {ds:.0f} m"
            if ds < 0.0 and vo > 0.5:
                return f"뒤에서 오는 {o.id}"
            if 0.0 <= ds < c["bypass_clear_len"]:
                return f"비킬 자리에 {o.id} {ds:.0f} m"
        return None

    def step(self, now, ego, path, objs):
        c = self.c
        out = dict(off=None, cap=None, stand=None)
        if not c.get("bypass", 1) or path is None or not path.ok():
            if self.st in ("SHIFT", "PASS"):
                out["off"] = 0.0
                self._ev("OFF 경로 없음 또는 우회 끔 -> 원래 차로")
            self.reset()
            return out
        x, y, _, v = ego
        b = self._blocker(ego, path, objs)
        if self.st == "IDLE" and b is not None:
            self.st, self.tid, self.since, self.ref, self.why, self.lost_t = "WAIT", b[0].id, now, path.extended(30.0), "", None
        if self.st == "IDLE":
            return out
        if self.st == "WAIT":
            if b is None:
                self.lost_t = self.lost_t or now
                if now - self.lost_t > 1.5:
                    self.reset()
                return out
            self.lost_t = None
            if b[0].id != self.tid:                  # 다른 것이 막음 -> 처음부터 기다림
                self.tid, self.since = b[0].id, now
            o, g, lo, el = b
            st_d = c["bypass_stand"]
            out["stand"] = (2, math.sqrt(2.0 * c["a_comf"] * max(g - st_d, 0.0)),
                            max(g - (st_d - c["standoff"]), 1.0), o.id)
            if v < 2.0:                              # 서 있거나 걷는 사람 뒤를 천천히 따라가는 중
                self.ref = path.extended(30.0)
                if now - self.since >= c["bypass_wait_s"] and now - self.last_try >= c["bypass_retry_s"]:
                    self.last_try = now
                    off_l = lo + el + c["half_width"] + c["bypass_gap"] + 0.3      # 왼쪽(맞은편 차로 쪽)
                    off_r = lo - el - c["half_width"] - c["bypass_gap"] - 0.3      # 오른쪽(길가 쪽, 차로 안에서만)
                    cands = ([off_l] if off_l <= c["bypass_max_off"] else []) + ([off_r] if -off_r <= c["bypass_max_off_right"] else [])
                    off = min(cands, key=abs) if cands else off_l
                    if not cands:
                        self.why = f"공간 없음 (왼쪽 {off_l:.1f} m / 오른쪽 {-off_r:.1f} m 필요)"
                    else:
                        bad = self._unsafe(ego, self.ref, objs, o.id, off)
                        if not bad:
                            ds_o = g + c["front_offset"] + el
                            clear, cwhy = self._clear(ego, self.ref, objs, o.id, off)
                            need = self._needed(self._pass_len(ds_o, el))
                            if clear < need:
                                bad = f"맞은편 차로가 {clear:.0f} m 까지만 비어 있음 ({cwhy}, 필요 {need:.0f} m)"
                        if bad:
                            self.why = "안전하지 않음: " + bad
                        else:
                            self.st, self.off, self.t, self.start_xy, self.why = "SHIFT", off, now, (x, y), ""
                            self.last_seen = (now, o.x, o.y, o.vx, o.vy)
                            out["off"] = off
                            self._ev(f"SHIFT {o.id} 옆으로 {off:+.1f} m ({now - self.since:.0f}s 기다림, 안전 확인)")
            return out
        # SHIFT / PASS
        s_e, _ = path.project(x, y)
        tgt = next((o for o in objs if o.id == self.tid), None)
        bad = self._unsafe(ego, self.ref, objs, self.tid, self.off)
        out["cap"] = c["bypass_kmh"] / 3.6
        _, ego_l = self.ref.project(x, y)
        if tgt is None and self.last_seen is not None:
            # 지나가는 중 인지에서 잠깐 빠짐 -> 마지막 위치·속도로 추정 (추정 위치를 지나쳐야 끝)
            t0, lx, ly, lvx, lvy = self.last_seen
            dt0 = min(now - t0, 6.0)
            tgt = Obj(id=self.tid, x=lx + lvx * dt0, y=ly + lvy * dt0, vx=lvx, vy=lvy, r=0.4, cls="pedestrian")
            self.lost_t = self.lost_t or now
            if now - self.lost_t > 8.0:
                out["off"] = 0.0
                self._ev(f"DONE {self.tid} 8 s 넘게 안 보임 -> 원래 차로")
                self.reset()
                return out
        elif tgt is None:
            out["off"] = 0.0
            self._ev(f"DONE {self.tid} 안 보임 -> 원래 차로")
            self.reset()
            return out
        else:
            self.lost_t = None
            self.last_seen = (now, tgt.x, tgt.y, tgt.vx, tgt.vy)
        ds, lo, el, eo, _ = self._geom(tgt, path, s_e)
        clear = abs(lo) - el - c["half_width"]
        rem = self._pass_len(ds, eo)
        free, fwhy = self._clear(ego, self.ref, objs, self.tid, self.off)
        if not bad and free < self._needed(rem):
            bad = f"맞은편 차로가 {free:.0f} m 까지만 비어 있음 ({fwhy}, 남은 {rem:.0f} m 에 필요 {self._needed(rem):.0f} m)"
        if self.st == "SHIFT":
            if clear >= c["bypass_gap"] and (lo < 0) == (self.off > 0):
                self.st = "PASS"
                self._ev(f"PASS {self.tid} 옆 틈 {clear:.1f} m, {c['bypass_kmh']:.0f} km/h 로 지나감")
            else:
                out["cap"] = 0.0                     # 경로가 옮겨지기 전에는 출발 안 함
                if bad or now - self.t > c["bypass_verify_s"]:
                    out["off"] = 0.0
                    self.why = ("안전하지 않음: " + bad) if bad else "Autoware 가 비킬 경로를 못 냄 (공간 없음)"
                    self._ev(f"CANCEL {self.why} -> 다시 기다림")
                    self.st, self.since, self.last_try = "WAIT", self.since, now
            return out
        # PASS
        if bad:
            if abs(ego_l) < 1.0 and ds - eo - c["front_offset"] > 2.0:
                # 아직 맞은편 차로로 거의 안 나감 -> 취소하고 원래 차로에서 기다림
                out["off"], out["cap"] = 0.0, 0.0
                self.why = "안전하지 않음: " + bad
                self._ev(f"CANCEL {self.why} -> 다시 기다림")
                self.st, self.last_try = "WAIT", now
                return out
            if free > rem + 15.0:
                # 이미 맞은편 차로로 나와 있고 남은 거리를 마칠 공간은 있음 -> 멈추지 않고 끝까지 지나감 (거기 서면 길을 막음)
                if not self.why.startswith("서두름"):
                    self.why = "서두름: " + bad
                    self._ev(f"KEEP 이미 비켜 나와 있어 끝까지 지나감 ({bad})")
            else:
                # 마칠 공간도 없음 -> 그 자리에 서서 기다림 (맞은편 차가 서거나 지나가길)
                out["cap"] = 0.0
                if not self.why.startswith("멈춤"):
                    self.why = "멈춤: " + bad
                    self._ev(f"STOP 맞은편이 가까워 그 자리에서 기다림 ({bad})")
        if ds < -(eo + 2.0) or now - self.t > 90.0:
            out["off"] = 0.0
            self._ev(f"DONE {self.tid} 지나감 -> 원래 차로")
            self.reset()
        return out


class Unstick:
    """12/16t path_optimizer 'outside drivable area' 정지로 갇혔을 때만 그 판정을 잠깐 끔.
    step() -> None | False(판정 끄기) | True(다시 켜기)"""

    def __init__(self, c):
        self.c = c
        self.since = None
        self.off = None          # (시각, x, y): 판정을 끈 때

    def step(self, now, ego, wall, free):
        c = self.c
        x, y, _, v = ego
        if self.off is not None:
            t0, x0, y0 = self.off
            if math.hypot(x - x0, y - y0) >= c["unstick_move_m"] or now - t0 >= c["unstick_max_s"]:
                self.off = None
                self.since = None
                return True
            return None
        if not c.get("unstick", 1) or not (wall and free and v < 0.1):
            self.since = None
            return None
        if self.since is None:
            self.since = now
        if now - self.since >= c["unstick_after_s"]:
            self.off = (now, x, y)
            return False
        return None


# ======================================================================
# ROS 2 연결부 (CARLA 로 옮길 때 이 부분만 교체)
# ======================================================================
class VelEst:
    """[sungju 12/15] clustering objects come with 0 m/s and changing ids: associate by position, fit velocity"""
    def __init__(self, win_s=1.2, gate=1.5, keep_s=1.0, min_span=0.4, min_disp=0.5, min_v=0.6, v_max=10.0):
        # [sungju 12/16r] gt 인지(교내 차가 속도 0)에서도 잡히게: 같은 id 먼저 잇고, 위치 문턱은 지난 시간에 맞춰 넓힘
        self.v_max = v_max
        self.tr = []
        self.win_s, self.gate, self.keep_s = win_s, gate, keep_s
        self.min_span, self.min_disp, self.min_v = min_span, min_disp, min_v

    def update(self, objs, now):
        self.tr = [t for t in self.tr if now - t["last"] < self.keep_s]
        used = set()
        for o in objs:
            best, bd = None, 1e9
            for i, t in enumerate(self.tr):
                if i in used:
                    continue
                lt, lx, ly = t["h"][-1]
                d = math.hypot(o.x - lx, o.y - ly)
                g = min(self.gate + self.v_max * max(now - lt, 0.0), 4.0)
                if t.get("id") == o.id and d < g + 2.0:
                    best = i
                    break
                if d < min(g, bd):
                    best, bd = i, d
            if best is None:
                self.tr.append({"h": [(now, o.x, o.y)], "last": now, "id": o.id})
                used.add(len(self.tr) - 1)
                continue
            used.add(best)
            t = self.tr[best]
            t["id"] = o.id
            if now - t["h"][-1][0] < 1e-3:
                continue                  # 같은 시각 중복 메시지
            t["h"].append((now, o.x, o.y))
            t["last"] = now
            t["h"] = [h for h in t["h"] if now - h[0] <= self.win_s]
            if math.hypot(o.vx, o.vy) > 0.2:
                continue
            h = t["h"]
            span = h[-1][0] - h[0][0]
            if len(h) < 3 or span < self.min_span:
                continue
            if math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2]) < self.min_disp:
                continue
            tm = sum(e[0] for e in h) / len(h)
            xm = sum(e[1] for e in h) / len(h)
            ym = sum(e[2] for e in h) / len(h)
            stt = sum((e[0] - tm) ** 2 for e in h)
            vx = sum((e[0] - tm) * (e[1] - xm) for e in h) / stt
            vy = sum((e[0] - tm) * (e[2] - ym) for e in h) / stt
            if math.hypot(vx, vy) >= self.min_v:
                o.vx, o.vy = vx, vy
        return objs


class CamFusion:
    """[sungju 12/15] give LiDAR objects a class from the front camera (cam_yolo.py -> UDP JSON with bearings)"""
    MAP = {"person": "pedestrian", "bicycle": "bicycle", "motorcycle": "motorcycle",
           "car": "car", "bus": "bus", "truck": "truck"}

    def __init__(self, port=47555, cam_fwd=4.3, max_age=0.5, keep_s=1.5, tol_deg=3.0):
        import socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", port))
        self.sock.setblocking(False)
        self.cam_fwd, self.max_age, self.keep_s, self.tol = cam_fwd, max_age, keep_s, tol_deg
        self.dets, self.t_det, self.labels, self.n_msg, self.ann = [], -1e9, [], 0, {}

    def poll(self, now):
        while True:
            try:
                data = self.sock.recv(65535)
            except (BlockingIOError, OSError):
                break
            try:
                self.dets = json.loads(data.decode()).get("dets", [])
                self.t_det = now
                self.n_msg += 1
            except ValueError:
                pass

    def apply(self, objs, ego, now):
        self.poll(now)
        x, y, yaw, _ = ego
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = x + self.cam_fwd * c, y + self.cam_fwd * s
        new = []
        if now - self.t_det < self.max_age:
            geo = []
            for o in objs:
                dx, dy = o.x - cx, o.y - cy
                fwd, lat = dx * c + dy * s, -dx * s + dy * c
                if fwd > 0.5:
                    geo.append((o, fwd, math.degrees(math.atan2(lat, fwd)), math.degrees(math.atan2(o.r, fwd))))
            for d in self.dets:
                cls = self.MAP.get(d.get("cls"))
                if cls is None:
                    continue
                best = None
                for o, fwd, b, w in geo:
                    if d.get("d") and abs(fwd - d["d"]) > max(3.0, 0.35 * d["d"]):
                        continue          # [sungju 12/15e] camera ground distance must roughly agree
                    if d["b_r"] - self.tol - w <= b <= d["b_l"] + self.tol + w:
                        if best is None or fwd < best[1]:
                            best = (o, fwd)
                if best is None and cls == "pedestrian" and d.get("d") and d["d"] < 40.0:
                    rb = math.radians(d["b_c"])
                    f2, l2 = d["d"] * math.cos(rb), d["d"] * math.sin(rb)
                    co = Obj(id="cam%d" % len(new), x=cx + f2 * c - l2 * s, y=cy + f2 * s + l2 * c,
                             r=0.4, cls="pedestrian", src="cam")
                    co.cam = True
                    objs.append(co)
                    if now - self.ann.get("cam", -1e9) > 30.0:
                        self.ann["cam"] = now
                        new.append(("cam-only", "pedestrian d=%.1fm" % d["d"]))
                if best is not None:
                    o = best[0]
                    if o.cls == "unknown":
                        o.cls = cls
                        o.cam = True
                        if now - self.ann.get(o.id, -1e9) > 30.0:
                            self.ann[o.id] = now
                            new.append((o.id, cls))
                    self.labels.append((o.x, o.y, cls, now))
        self.labels = [l for l in self.labels if now - l[3] < self.keep_s]
        for o in objs:
            if o.cls != "unknown":
                continue
            for lx, ly, lc, lt in reversed(self.labels):
                if math.hypot(o.x - lx, o.y - ly) < 1.5:
                    o.cls = lc
                    o.cam = True
                    self.labels.append((o.x, o.y, lc, lt))
                    break
        return new


def run_ros():
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from autoware_perception_msgs.msg import PredictedObjects
        from autoware_planning_msgs.msg import Trajectory
        from autoware_internal_planning_msgs.msg import VelocityLimit
    except ImportError as e:
        sys.exit(f"ROS 메시지 import 실패: {e}\n  source ~/autoware/install/setup.bash 를 먼저 하세요.")
    try:
        from autoware_internal_planning_msgs.msg import VelocityLimitClearCommand
    except ImportError:
        VelocityLimitClearCommand = None

    LABEL = {0: "unknown", 1: "car", 2: "truck", 3: "bus", 4: "trailer", 5: "motorcycle", 6: "bicycle", 7: "pedestrian"}

    class SupervisorNode(Node):
        def __init__(self):
            super().__init__("safety_supervisor")
            self.declare_parameter("objects_topic", "/perception/object_recognition/objects")
            # [통합] 1.9.0 컨테이너 + 소스 빌드 둘 다
            self.declare_parameter("trajectory_topic", "/planning/scenario_planning/trajectory,/planning/trajectory")
            self.declare_parameter("log_dir", os.path.expanduser("~/sv_logs"))
            self.sup = Supervisor(stops=load_route_stops())
            # [통합] 판단 연결
            self.judge, self.judge_t = None, 0.0
            self.jhold = JudgeHold()
            self.policy_why = ""
            self.enabled = True
            self.ego = None            # (x, y, yaw, v)
            self.odom_t = 0.0
            self.path = None
            self.real_objs = []
            self.virtual = []          # (Obj, 만료 시각)
            self.frame_warned = False
            self.active = False        # 우리가 제한을 걸고 있는가
            self.last_pub = (None, 0.0)
            self.gate_estop = False
            self.contact_latch = None          # [sungju 12/15] contact suspected -> stop until operator 'clear'
            self.hold_gap = 1e9
            self.hold = False          # 서 있는 장애물 앞에서 정지를 유지하는가(기어서 통과 방지)
            self.t0 = time.monotonic()

            be = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
            self.create_subscription(Odometry, "/localization/kinematic_state", self.on_odom, be)
            for t in self.get_parameter("trajectory_topic").value.split(","):
                self.create_subscription(Trajectory, t.strip(), self.on_traj, be)
            self.create_subscription(String, "/shuttle/judgement/state", self.on_judge, 10)        # [통합]
            self.create_subscription(String, "/shuttle/judgement/hold", self.on_judge_hold, latched)  # [통합]
            self.pub_state = self.create_publisher(String, "/shuttle/safety/state", 10)             # [통합]
            self.create_subscription(PredictedObjects, self.get_parameter("objects_topic").value, self.on_objs, be)
            self.create_subscription(String, "/safety_supervisor/cmd", self.on_cmd, 10)
            # [통합] 원본은 /planning/scenario_planning/max_velocity 에 바로 냄. 그런데 그 토픽은 Autoware
            # external_velocity_limit_selector 의 출력이라 선택기 값과 서로 덮어씀. 선택기 입력(_candidates, sender 별로 받아
            # 가장 낮은 값을 고름)으로 보내는 것을 기본으로 함. 원본처럼 하려면 --ros-args -p limit_topic:=/planning/scenario_planning/max_velocity
            self.declare_parameter("limit_topic", "/planning/scenario_planning/max_velocity_candidates")
            self.pub_limit = self.create_publisher(VelocityLimit, self.get_parameter("limit_topic").value, latched)
            self.pub_clear = None
            if VelocityLimitClearCommand is not None:
                self.pub_clear = self.create_publisher(
                    VelocityLimitClearCommand, "/planning/scenario_planning/clear_velocity_limit", latched)
            self.pub_status = self.create_publisher(String, "/safety_supervisor/status", 10)
            self.cli_estop = self.create_client(Trigger, "/control/vehicle_cmd_gate/external_emergency_stop")
            self.cli_estop_clear = self.create_client(Trigger, "/control/vehicle_cmd_gate/clear_external_emergency_stop")
            # 12/16t 막힘 풀기 (path_optimizer 'outside drivable area')
            self.unstick = Unstick(self.sup.c)
            self.da_wall_t = -1e9
            self.declare_parameter("path_optimizer", "/planning/scenario_planning/lane_driving/motion_planning/path_optimizer")
            po = self.get_parameter("path_optimizer").value
            try:
                from visualization_msgs.msg import MarkerArray
                from rcl_interfaces.srv import SetParameters
                self.create_subscription(MarkerArray, po + "/virtual_wall", self.on_po_wall, 10)
                self.cli_po_param = self.create_client(SetParameters, po + "/set_parameters")
            except ImportError:
                self.cli_po_param = None
            # 12/16t 우회: Autoware side_shift 에 옆으로 옮기기 요청 (시뮬 시각 stamp 필요)
            self.sim_stamp = None
            self.byp_pub_t, self.byp_off, self.byp_ready = -1e9, 0.0, False
            self.declare_parameter("bpp", "/planning/scenario_planning/lane_driving/behavior_planning/behavior_path_planner")
            bpp = self.get_parameter("bpp").value
            try:
                from tier4_planning_msgs.msg import LateralOffset
                from rcl_interfaces.srv import SetParameters
                self.LateralOffset = LateralOffset
                self.pub_lat = self.create_publisher(LateralOffset, bpp + "/input/lateral_offset", 1)
                self.cli_bpp_param = self.create_client(SetParameters, bpp + "/set_parameters")
            except ImportError:
                self.pub_lat = self.cli_bpp_param = None

            d = os.path.join(self.get_parameter("log_dir").value, time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(d, exist_ok=True)
            self.log_dir = d
            self.f_tick = open(os.path.join(d, "tick.csv"), "w", newline="")
            self.w_tick = csv.writer(self.f_tick)
            self.w_tick.writerow(["t", "x", "y", "v_kmh", "tier", "cap_kmh", "ttc", "gap", "obj", "curve_cap_kmh",
                                  "end_cap_kmh", "n_obj", "enabled", "published_kmh", "reason",
                                  "path_len", "obj_s", "obj_l"])   # [sungju 12/16r] 궤적 길이, 물체 투영 (s - s_e, 횡거리)
            self.f_ev = open(os.path.join(d, "events.csv"), "w", newline="")
            self.w_ev = csv.writer(self.f_ev)
            self.w_ev.writerow(["t", "kind", "detail"])
            self.create_timer(0.1, self.tick)
            self.create_timer(0.5, self.pub_stat)
            self.create_timer(0.2, self.pub_safety_state)       # [통합] 5 Hz
            self.n_tick = 0
            self.get_logger().info(f"safety_supervisor 시작. 로그: {d}")
            self.get_logger().info("명령: enable|inject|set|status|params -> /safety_supervisor/cmd")

        # ---------- 입력 ----------
        def on_odom(self, m):
            q = m.pose.pose.orientation
            self.ego = (m.pose.pose.position.x, m.pose.pose.position.y, 2.0 * math.atan2(q.z, q.w),
                        m.twist.twist.linear.x)
            self.odom_t = time.monotonic()
            self.sim_stamp = m.header.stamp      # 12/16t side_shift 요청 stamp

        def on_traj(self, m):
            pts = [(p.pose.position.x, p.pose.position.y) for p in m.points]
            self.path = Path(pts) if len(pts) >= 2 else None

        def on_objs(self, m):
            if m.header.frame_id and m.header.frame_id != "map" and not self.frame_warned:
                self.get_logger().warn(f"객체 frame_id={m.header.frame_id} (map 이 아님). 좌표 변환 없이 사용 중이라 결과가 틀릴 수 있음")
                self.frame_warned = True
            out = []
            for po in m.objects:
                p = po.kinematics.initial_pose_with_covariance.pose
                yaw = 2.0 * math.atan2(p.orientation.z, p.orientation.w)
                tw = po.kinematics.initial_twist_with_covariance.twist.linear
                vx = tw.x * math.cos(yaw) - tw.y * math.sin(yaw)
                vy = tw.x * math.sin(yaw) + tw.y * math.cos(yaw)
                lab = 0
                if po.classification:
                    lab = max(po.classification, key=lambda k: k.probability).label
                dims = po.shape.dimensions
                r = min(max(0.5 * max(dims.x, dims.y), 0.3), 3.0)
                out.append(Obj(id=bytes(po.object_id.uuid).hex()[:6], x=p.position.x, y=p.position.y,
                               vx=vx, vy=vy, r=r, cls=LABEL.get(lab, "unknown"), src="real",
                               yaw=yaw, hl=max(0.5 * max(dims.x, dims.y), 0.3), wd=max(0.5 * min(dims.x, dims.y), 0.3)))
            if not hasattr(self, "vest"):
                self.vest = VelEst()
                self.sup.c.setdefault("vel_est", 1)
            if self.sup.c.get("vel_est", 1):
                st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9   # [sungju 12/16r] 시뮬 시각 (실시간과 다를 수 있음)
                self.vest.update(out, st if st > 0 else time.monotonic())
            if not hasattr(self, "camf"):
                self.camf = None
                try:
                    self.camf = CamFusion()
                    self.get_logger().info("[CAM] listening for camera detections on udp 127.0.0.1:47555")
                except OSError as e:
                    self.get_logger().warn(f"[CAM] fusion off: {e}")
                for k, v in (("ped_zone", 4.0), ("ped_look", 35.0), ("ped_kmh", 7.0), ("cam_fusion", 1), ("ped_stand", 7.5), ("ped_a", 0.6)):
                    self.sup.c.setdefault(k, v)
            if self.camf is not None and self.ego is not None and self.sup.c.get("cam_fusion", 1):
                for oid, cls in self.camf.apply(out, self.ego, time.monotonic()):
                    self.event("CAM", f"{oid} -> {cls}")
            self.real_objs = out

        def on_judge(self, m):            # [통합]
            try:
                self.judge, self.judge_t = json.loads(m.data), time.monotonic()
            except ValueError:
                pass

        def on_judge_hold(self, m):       # [통합]
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            was = self.jhold.on
            self.jhold.set(d.get("hold"), d.get("reason", ""))
            if was != self.jhold.on:
                self.event("JUDGE_HOLD", f"{'ON ' + self.jhold.reason if self.jhold.on else 'OFF'}")

        # ---------- 명령 ----------
        def say(self, s):
            self.get_logger().info(s)

        def on_cmd(self, m):
            a = m.data.split()
            if not a:
                return
            try:
                if a[0] == "enable" and len(a) == 2:
                    self.enabled = a[1] == "on"
                    if not self.enabled:
                        self.release()
                    self.say(f"감시 {'ON' if self.enabled else 'OFF (판단/로그만, 제한은 내보내지 않음)'}")
                elif a[0] == "inject":
                    self.inject(a[1:])
                elif a[0] == "set" and len(a) == 3:
                    if a[1] not in self.sup.c:
                        self.say(f"모르는 파라미터: {a[1]}")
                    else:
                        self.sup.c[a[1]] = type(self.sup.c[a[1]])(float(a[2]))
                        self.say(f"{a[1]} = {self.sup.c[a[1]]}")
                elif a[0] == "clear":
                    self.event("LATCH", f"OFF by operator (was: {self.contact_latch})")
                    self.contact_latch = None
                elif a[0] == "params":
                    self.say(json.dumps(self.sup.c, ensure_ascii=False))
                elif a[0] == "status":
                    self.say(self.status_line())
                else:
                    self.say("알 수 없는 명령. 파일 상단 설명 참조")
            except Exception as e:  # 잘못된 입력으로 노드가 죽지 않게
                self.say(f"명령 오류: {e}")

        def inject(self, a):
            if a[0] == "clear":
                self.virtual = []
                self.say("가상 객체 제거")
                return
            if self.ego is None or self.path is None or not self.path.ok():
                self.say("차량 위치/경로가 아직 없어 주입할 수 없음 (경로 설정 후 시도)")
                return
            s_e, _ = self.path.project(self.ego[0], self.ego[1])
            S = float(a[1])
            px, py, hd = self.path.at(s_e + self.ego_front() + S)
            nx, ny = -math.sin(hd), math.cos(hd)
            n = len(self.virtual) + 1
            if a[0] == "cross":
                lat = float(a[2])
                sp = (float(a[3]) if len(a) > 3 else 5.0) / 3.6     # 입력 km/h -> m/s
                sg = -1.0 if lat > 0 else 1.0
                o = Obj(f"v{n}", px + nx * lat, py + ny * lat, sg * nx * sp, sg * ny * sp, 0.4, "pedestrian", "virtual")
            elif a[0] == "static":
                lat = float(a[2]) if len(a) > 2 else 0.0
                o = Obj(f"v{n}", px + nx * lat, py + ny * lat, 0.0, 0.0, 0.6, "pedestrian", "virtual")
            elif a[0] == "walk":
                lat, vl = float(a[2]), float(a[3]) / 3.6              # 입력 km/h -> m/s
                o = Obj(f"v{n}", px + nx * lat, py + ny * lat, math.cos(hd) * vl, math.sin(hd) * vl, 0.4, "pedestrian", "virtual")
            else:
                self.say("inject cross|static|walk|clear")
                return
            self.virtual.append([o, time.monotonic() + 30.0, time.monotonic()])
            self.say(f"가상 보행자 {o.id} 주입 ({a[0]}) x={o.x:.1f} y={o.y:.1f} v=({o.vx:.2f},{o.vy:.2f}) [30초 후 자동 제거]")
            self.event("INJECT", f"{' '.join(a)} -> {o.id}")

        def ego_front(self):
            return self.sup.c["front_offset"]

        def virtual_now(self, now):
            out, keep = [], []
            for o, exp, t0 in self.virtual:
                if now > exp:
                    continue
                dt = now - t0
                out.append(Obj(o.id, o.x + o.vx * dt, o.y + o.vy * dt, o.vx, o.vy, o.r, o.cls, "virtual"))
                keep.append([o, exp, t0])
            self.virtual = keep
            return out

        # ---------- 출력 ----------
        def send_limit(self, kmh, strong):
            m = VelocityLimit()
            m.stamp = self.get_clock().now().to_msg()
            m.max_velocity = float(kmh) / 3.6
            m.use_constraints = False
            m.sender = "safety_supervisor"
            if strong:
                try:
                    acc = getattr(self, "_acc", 4.0)
                    m.constraints.min_acceleration = -acc
                    m.constraints.min_jerk = -6.0 if acc >= 3.5 else -3.0
                    m.constraints.max_jerk = 6.0
                    m.use_constraints = True
                except AttributeError:
                    pass
            self.pub_limit.publish(m)

        def release(self):
            if self.active:
                if self.pub_clear is not None:
                    c = VelocityLimitClearCommand()
                    c.stamp = self.get_clock().now().to_msg()
                    c.command = True
                    c.sender = "safety_supervisor"
                    self.pub_clear.publish(c)
                else:
                    self.send_limit(self.sup.c["free_kmh"], False)
                self.active = False
                self.last_pub = (None, time.monotonic())
            self.hold = False
            self.sup.release_hold()
            self.set_gate_estop(False)

        def set_gate_estop(self, on):
            if on == self.gate_estop or not self.sup.c["use_gate_estop"]:
                return
            cli = self.cli_estop if on else self.cli_estop_clear
            if cli.service_is_ready():
                cli.call_async(Trigger.Request())
                self.gate_estop = on
                self.event("GATE_ESTOP", "ON" if on else "CLEAR")

        def on_po_wall(self, m):          # 12/16t
            if any(k.action == 0 and "outside drivable area" in k.text for k in m.markers):
                self.da_wall_t = time.monotonic()

        def setup_side_shift(self):          # 12/16t 맞은편 차로로도 옮김(mode 2 는 같은 방향 차로만 넣어 0.4 m 만 옮겨짐).
            #                                   비킬 쪽 안전·공간은 Bypass._unsafe 와 '물체를 1 m 넘게 띄우는 경로가 나왔는지' 확인으로 봄
            if self.cli_bpp_param is None or not self.cli_bpp_param.service_is_ready():
                return False
            from rcl_interfaces.srv import SetParameters
            from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
            P = lambda n, v: Parameter(name="side_shift." + n, value=(
                ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=v) if isinstance(v, int)
                else ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(v))))
            req = SetParameters.Request()
            req.parameters = [P("drivable_area_check_mode", 0), P("min_shifting_speed", 1.5), P("shifting_lateral_jerk", 0.5),
                              P("min_distance_to_start_shifting", 2.0), P("min_shifting_distance", 5.0)]
            self.cli_bpp_param.call_async(req)
            return True

        def pub_bypass(self, now):           # 12/16t
            if self.pub_lat is None or self.sim_stamp is None:
                return
            if not self.byp_ready:                      # 노드가 뜨면 한 번 side_shift 설정
                self.byp_ready = self.setup_side_shift()
                if self.byp_ready:
                    self.event("BYPASS", "side_shift 설정: 면 검사는 감시가 함(맞은편 차로까지), 서 있다가도 짧게 옮김")
            bo, st = self.sup.byp_out, self.sup.byp.st
            if bo["off"] is not None:
                self.byp_off = bo["off"]
            elif st == "IDLE" and self.byp_off != 0.0:
                self.byp_off = 0.0
            # 바뀔 때 바로, 우회 중에는 1 s 마다 다시 (side_shift 는 stamp 가 바뀐 요청만 받음)
            if bo["off"] is not None or (st in ("SHIFT", "PASS") and now - self.byp_pub_t > 1.0):
                m = self.LateralOffset()
                m.stamp = self.sim_stamp
                m.lateral_offset = float(self.byp_off)
                self.pub_lat.publish(m)
                self.byp_pub_t = now

        def set_da_stop(self, on):          # 12/16t path_optimizer option.enable_outside_drivable_area_stop
            if self.cli_po_param is None or not self.cli_po_param.service_is_ready():
                self.event("UNSTICK", "path_optimizer set_parameters 서비스 없음")
                return
            from rcl_interfaces.srv import SetParameters
            from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
            req = SetParameters.Request()
            req.parameters = [Parameter(name="option.enable_outside_drivable_area_stop",
                                        value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(on)))]
            self.cli_po_param.call_async(req)

        def event(self, kind, detail):
            self.w_ev.writerow([f"{time.monotonic() - self.t0:.2f}", kind, detail])
            self.f_ev.flush()
            self.get_logger().info(f"[{kind}] {detail}")

        # ---------- 주기 처리 ----------
        def tick(self):
            now = time.monotonic()
            if self.ego is None:
                return
            objs = self.real_objs + self.virtual_now(now)
            self.sup.enabled = self.enabled            # [sungju 12/16r] HOLD 는 Supervisor 가 관리
            cf = getattr(self, "camf", None)           # 12/16t 우회 안전 판단에 앞 카메라 차량 (멀리 있는 맞은편 차)
            if cf is not None:
                cf.poll(now)
                ok = now - cf.t_det < 1.0
                self.sup.byp.cam = dict(ok=ok, fwd=cf.cam_fwd, veh=[(d.get("d"), d.get("b_c", 0.0)) for d in cf.dets
                                                                if d.get("cls") in ("car", "bus", "truck", "motorcycle")] if ok else [])
            else:
                self.sup.byp.cam = dict(ok=False, veh=[], fwd=4.3)
            d = self.sup.step(now, self.ego, self.path, objs, now - self.odom_t)
            self.pub_bypass(now)                       # 12/16t
            for kind, text in self.sup.hold_events:
                self.event(kind, text)
            self.sup.hold_events.clear()
            for ev in self.sup.events:
                kind = ev.pop("kind")
                self.event(kind, json.dumps(ev, ensure_ascii=False))
            self.sup.events.clear()

            cap_kmh = d.cap * 3.6
            # [통합] 운행 속도 정책·판단 정지 요청과 합침 (이 노드가 속도 제한의 유일한 발행자)
            pol_kmh, self.policy_why = policy_cap(self.judge, self.ego, now, self.judge_t)
            jh_kmh, jh_gate = self.jhold.cap(self.ego[3])
            safety_kmh = cap_kmh if self.enabled else 1e9
            cap_kmh = min(safety_kmh, pol_kmh, 1e9 if jh_kmh is None else jh_kmh)
            if self.contact_latch and self.enabled:
                cap_kmh = 0.0
            # [sungju 12/15f] BRAKE: allow only the decel that is really needed (x1.4), 1.0..4.0 m/s2.
            # EMERGENCY and judgement hold keep the old hard limit (4.0)
            sd = max(d.gap - self.sup.c["standoff"], 0.1)
            areq = self.ego[3] ** 2 / (2.0 * sd) if d.gap < 1e8 else 0.0
            # [sungju 12/16o] judgement hold (U-turn wait) stops gently; EMERGENCY stays hard
            self._acc = 4.0 if d.tier >= 3 else (1.5 if (jh_kmh is not None and d.tier < 2) else min(4.0, max(1.2, 1.5 * areq)))
            pub_kmh = None
            if True:      # [통합] 감시 OFF 여도 운행 정책·판단 요청은 내보냄 (원본: if self.enabled)
                if cap_kmh < self.sup.c["free_kmh"]:
                    pub_kmh = cap_kmh
                    prev, tp = self.last_pub
                    if prev is None or abs(prev - cap_kmh) > 0.5 or now - tp > 1.0 or d.tier == 3:
                        self.send_limit(cap_kmh, (d.tier >= 2 and self.enabled) or jh_kmh is not None)
                        self.last_pub = (cap_kmh, now)
                    self.active = True
                else:
                    self.release()
                # 정지 유지(hold): 회랑 안 물체 앞 standoff+1.5 m 이내에서 느리게 서면 장애물이 사라질 때까지 정지를 유지한다.
                # (속도 제한 0 만으로는 Autoware 가 0.3 m/s 로 기어가 물체를 통과해 버린다)
                c = self.sup.c
                was_hold = self.hold
                # [sungju 12/16r] HOLD 켜기/풀기는 Supervisor._hold_update (물체 자리 기억 + 1.5 s 연속 비었을 때만 해제)
                self.hold = self.sup.hold
                self.hold_gap = self.sup.hold_gap
                # [sungju 12/15] contact latch: hit while moving, or object vanished right at the bumper
                if self.enabled and self.contact_latch is None:
                    if (d.tier == 3 or self.hold) and max(d.gap, d.clr) <= c.get("contact_gap", 0.5) and self.ego[3] > 0.5:   # 12/16t 옆 간격도 봄
                        self.contact_latch = f"hit {d.obj} gap={d.gap:.1f}m v={self.ego[3] * 3.6:.1f}km/h"
                    elif was_hold and not self.hold and self.hold_gap <= c.get("vanish_gap", 0.4) and getattr(self.sup, "hold_vanished", True):   # 12/16t
                        self.contact_latch = f"vanished at bumper ({self.hold_gap:.1f}m)"
                    elif d.tier == 3 and self.ego[3] > 0.5 and self.sup.hold_off and now - self.sup.hold_off[0] < c.get("relatch_s", 3.0):
                        # [sungju 12/16r] HOLD 풀고 곧바로 같은 자리 물체에 비상 -> 접촉 의심
                        o = next((o for o in objs if o.id == d.obj), None)
                        if o is not None and math.hypot(o.x - self.sup.hold_off[1], o.y - self.sup.hold_off[2]) < 2.0:
                            self.contact_latch = f"EMERGENCY {d.obj} {now - self.sup.hold_off[0]:.1f}s after HOLD OFF"
                    if self.contact_latch:
                        self.event("LATCH", "ON contact suspected: " + self.contact_latch + " -> check, then cmd 'clear'")
                want_estop = (self.enabled and ((d.hard and self.ego[3] > 0.3) or self.hold or bool(self.contact_latch))) or jh_gate   # [통합] jh_gate
                self.set_gate_estop(want_estop)
                if not want_estop and self.gate_estop and self.ego[3] < 0.05:
                    self.set_gate_estop(False)
                # 12/16t 막힘 풀기: 감시·판단·잠금 모두 정지 이유가 없는데 path_optimizer 면 밖 벽으로만 서 있을 때
                free = (self.enabled and d.tier == 0 and not self.hold and not self.contact_latch
                        and not self.jhold.on and not want_estop)
                act = self.unstick.step(now, self.ego, now - self.da_wall_t < 1.5, free)
                if act is not None:
                    self.set_da_stop(act)
                    self.event("UNSTICK", ("ON 면 밖 정지 판정 다시 켬" if act else
                                           f"OFF 유턴·급한 꺾임 앞에서 'outside drivable area' 로 {self.sup.c['unstick_after_s']:.0f}s 갇힘 -> 판정 잠깐 끔"))

            if d.tier != getattr(self, "_prev_tier", 0):
                self.event("TIER", f"{TIERS[getattr(self, '_prev_tier', 0)]} -> {TIERS[d.tier]} | {d.reason}")
                self._prev_tier = d.tier
            self.w_tick.writerow([f"{now - self.t0:.2f}", f"{self.ego[0]:.2f}", f"{self.ego[1]:.2f}",
                                  f"{self.ego[3] * 3.6:.1f}", TIERS[d.tier], f"{min(cap_kmh, 99):.1f}",
                                  f"{min(d.ttc, 99):.2f}", f"{min(d.gap, 999):.1f}", d.obj,
                                  f"{min(d.curve_cap * 3.6, 99):.1f}", f"{min(d.end_cap * 3.6, 99):.1f}",
                                  d.n_obj, int(self.enabled), "" if pub_kmh is None else f"{pub_kmh:.1f}", d.reason,
                                  f"{d.plen:.1f}", f"{d.so:.1f}", f"{d.lo:.2f}"])
            self.n_tick += 1
            if self.n_tick % 10 == 0:
                self.f_tick.flush()

        def status_line(self):
            d = self.sup.last
            v = 0.0 if self.ego is None else self.ego[3] * 3.6
            return (f"{'ON' if self.enabled else 'OFF'} 단계={TIERS[d.tier]} 속도={v:.1f}km/h "
                    f"제한={min(d.cap * 3.6, 99):.1f}km/h 객체={d.n_obj}(가상 {len(self.virtual)}) "
                    f"경로={'있음' if self.path else '없음'} 정책={self.policy_why} "
                    f"판단정지={'ON ' + self.jhold.reason if self.jhold.on else 'OFF'} 사유={d.reason}")

        def pub_safety_state(self):       # [통합]
            m = String()
            st = safety_state(self.sup.last, self.hold, self.jhold, self.enabled)
            if self.contact_latch and self.enabled:
                st = {"state": "HOLD", "reason": "CONTACT? operator check: " + self.contact_latch}
            m.data = json.dumps(st, ensure_ascii=False)
            self.pub_state.publish(m)

        def pub_stat(self):
            m = String()
            m.data = self.status_line()
            self.pub_status.publish(m)

    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except ImportError:
        rclpy.init()
    node = SupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.release()
        except Exception as e:
            print('release failed:', e)
        node.f_tick.close()
        node.f_ev.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run_ros()
