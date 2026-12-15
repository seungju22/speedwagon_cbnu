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
)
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
        self._follow = None                # [통합] 따라가는 물체 (id, 속도, 간격, 원하는 간격)
        for o in objs:
            if math.hypot(o.x - x, o.y - y) > 80.0:
                continue
            so, lo = path.project(o.x, o.y)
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
            if abs(lo) - ext_lat <= hw and so > s_e:
                gap = so - s_e - c["front_offset"] - ext_lon
                cand.append((gap / max(veff - vo_al, 0.1), gap / max(vpl - vo_al, 0.1), gap, True))
            # (b) 움직이는 객체: 앞으로 horizon 안에 내 앞범퍼 경로와 만나는가
            leading = bool(cand) and c.get("follow") and vo_al >= c["follow_min_v"]   # [통합] 앞에서 같은 방향: (a) 로만 판단
            if math.hypot(o.vx, o.vy) > 0.2 and not leading:
                t = 0.2
                while t <= c["horizon"]:
                    ex, ey, _ = path.at(s_e + c["front_offset"] + vpl * t)
                    if math.hypot(o.x + o.vx * t - ex, o.y + o.vy * t - ey) < hw + o.r:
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

        (tier, cap, ttc, gap, oid), s_e = self.assess_objects(ego, path, objs)
        d.s_e, d.n_obj, d.ttc, d.gap, d.obj = s_e, len(objs), ttc, gap, oid
        d.tier, d.cap = tier, cap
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
        d.reason = " | ".join(reasons)

        self._arrival_and_stall(now, ego, path, d, no_path)
        self.last = d
        return d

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


# ======================================================================
# ROS 2 연결부 (CARLA 로 옮길 때 이 부분만 교체)
# ======================================================================
class VelEst:
    """[sungju 12/15] clustering objects come with 0 m/s and changing ids: associate by position, fit velocity"""
    def __init__(self, win_s=1.0, gate=1.5, keep_s=0.6, min_span=0.5, min_disp=0.5, min_v=0.6):
        self.tr = []
        self.win_s, self.gate, self.keep_s = win_s, gate, keep_s
        self.min_span, self.min_disp, self.min_v = min_span, min_disp, min_v

    def update(self, objs, now):
        self.tr = [t for t in self.tr if now - t["last"] < self.keep_s]
        used = set()
        for o in objs:
            best, bd = None, self.gate
            for i, t in enumerate(self.tr):
                if i in used:
                    continue
                _, lx, ly = t["h"][-1]
                d = math.hypot(o.x - lx, o.y - ly)
                if d < bd:
                    best, bd = i, d
            if best is None:
                self.tr.append({"h": [(now, o.x, o.y)], "last": now})
                used.add(len(self.tr) - 1)
                continue
            used.add(best)
            t = self.tr[best]
            t["h"].append((now, o.x, o.y))
            t["last"] = now
            t["h"] = [h for h in t["h"] if now - h[0] <= self.win_s]
            if math.hypot(o.vx, o.vy) > 0.2:
                continue
            h = t["h"]
            span = h[-1][0] - h[0][0]
            if len(h) < 4 or span < self.min_span:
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

            d = os.path.join(self.get_parameter("log_dir").value, time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(d, exist_ok=True)
            self.log_dir = d
            self.f_tick = open(os.path.join(d, "tick.csv"), "w", newline="")
            self.w_tick = csv.writer(self.f_tick)
            self.w_tick.writerow(["t", "x", "y", "v_kmh", "tier", "cap_kmh", "ttc", "gap", "obj", "curve_cap_kmh",
                                  "end_cap_kmh", "n_obj", "enabled", "published_kmh", "reason"])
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
                self.vest.update(out, time.monotonic())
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
            self.set_gate_estop(False)

        def set_gate_estop(self, on):
            if on == self.gate_estop or not self.sup.c["use_gate_estop"]:
                return
            cli = self.cli_estop if on else self.cli_estop_clear
            if cli.service_is_ready():
                cli.call_async(Trigger.Request())
                self.gate_estop = on
                self.event("GATE_ESTOP", "ON" if on else "CLEAR")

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
            d = self.sup.step(now, self.ego, self.path, objs, now - self.odom_t)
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
                if self.enabled and d.tier >= 2 and d.gap <= c["standoff"] + 1.5 and self.ego[3] < c.get("hold_v", 0.5) and not self.hold:
                    self.hold = True
                    self.hold_gap = d.gap
                    self.event("HOLD", f"ON {d.obj} gap={d.gap:.1f}m")
                if self.hold and (d.tier < 2 or d.gap > c["standoff"] + 4.0):   # [sungju 12/15i] CAUTION is not a stop reason
                    self.hold = False
                    self.event("HOLD", "OFF 장애물이 회랑을 벗어남")
                if self.hold:
                    self.hold_gap = min(self.hold_gap, d.gap)
                # [sungju 12/15] contact latch: hit while moving, or object vanished right at the bumper
                if self.enabled and self.contact_latch is None:
                    if (d.tier == 3 or self.hold) and d.gap <= c.get("contact_gap", 0.5) and self.ego[3] > 0.5:
                        self.contact_latch = f"hit {d.obj} gap={d.gap:.1f}m v={self.ego[3] * 3.6:.1f}km/h"
                    elif was_hold and not self.hold and self.hold_gap <= c.get("vanish_gap", 0.4):
                        self.contact_latch = f"vanished at bumper ({self.hold_gap:.1f}m)"
                    if self.contact_latch:
                        self.event("LATCH", "ON contact suspected: " + self.contact_latch + " -> check, then cmd 'clear'")
                want_estop = (self.enabled and ((d.hard and self.ego[3] > 0.3) or self.hold or bool(self.contact_latch))) or jh_gate   # [통합] jh_gate
                self.set_gate_estop(want_estop)
                if not want_estop and self.gate_estop and self.ego[3] < 0.05:
                    self.set_gate_estop(False)

            if d.tier != getattr(self, "_prev_tier", 0):
                self.event("TIER", f"{TIERS[getattr(self, '_prev_tier', 0)]} -> {TIERS[d.tier]} | {d.reason}")
                self._prev_tier = d.tier
            self.w_tick.writerow([f"{now - self.t0:.2f}", f"{self.ego[0]:.2f}", f"{self.ego[1]:.2f}",
                                  f"{self.ego[3] * 3.6:.1f}", TIERS[d.tier], f"{min(cap_kmh, 99):.1f}",
                                  f"{min(d.ttc, 99):.2f}", f"{min(d.gap, 999):.1f}", d.obj,
                                  f"{min(d.curve_cap * 3.6, 99):.1f}", f"{min(d.end_cap * 3.6, 99):.1f}",
                                  d.n_obj, int(self.enabled), "" if pub_kmh is None else f"{pub_kmh:.1f}", d.reason])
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
