"""정류장·노선 데이터. 팀 노선 파일(규민 handoff4 circulation_v33k_r1_sprinter.yaml)을 그대로 읽는다.

기본 지도 = 동결 판 (CARLA xodr v3.26 + Lanelet2 v3.3zb, 승강장 v33k). 스프린터만 있음.
옛 판(v3.3d, 프리우스·스프린터)은 config/routes/old_v33d/ 에 남겨 둠: SHUTTLE_MAP=v33d
"""
import math
import os

import json

try:
    import yaml
except ImportError:          # PyYAML 이 없는 컴퓨터(윈도우 msys 파이썬 등): 같은 이름의 .json 사본을 읽음
    yaml = None


def load_yaml(f):
    """열린 yaml 파일 -> dict. PyYAML 이 없으면 옆의 <이름>.json (tools/yaml2json.py 로 만든 사본)"""
    if yaml is not None:
        return yaml.safe_load(f)
    jp = os.path.splitext(f.name)[0] + ".json"
    if not os.path.exists(jp):
        raise ImportError(f"PyYAML 이 없고 {jp} 도 없음: pip install pyyaml")
    with open(jp, encoding="utf-8") as g:
        return json.load(g)

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
R_DIR = os.path.join(HERE, "config", "routes")
OLD = os.path.join(R_DIR, "old_v33d")

MAPS = {
    "v33zb": {   # 동결 판 (규민 handoff4, 11/27)
        "route": {"sprinter": os.path.join(R_DIR, "circulation_v33k_r1_sprinter.yaml")},
        # 반대 방향 후보 (tools/make_reverse_route.py). 캠퍼스 안에서 정문 안쪽 남동쪽 승강장으로 갈 길이 없어
        # 정문은 같은 쪽(main_gate_inner_nw)을 씀 -> 한 바퀴 4020 m (정방향 3430 m 보다 김)
        "reverse": {"sprinter": os.path.join(R_DIR, "circulation_v33zb_reverse_sprinter.yaml")},
        "uturns": os.path.join(HERE, "config", "uturns_v33zb.yaml"),
    },
    "v33d": {    # 옛 판
        "route": {"prius": os.path.join(OLD, "circulation_v33d_r1.yaml"),
                  "sprinter": os.path.join(OLD, "circulation_v33d_r1_sprinter.yaml")},
        "reverse": {"prius": os.path.join(OLD, "circulation_v33d_reverse.yaml"),
                    "sprinter": os.path.join(OLD, "circulation_v33d_reverse_sprinter.yaml")},
        "uturns": os.path.join(OLD, "uturns_v33d.yaml"),
    },
}
MAP = os.environ.get("SHUTTLE_MAP", "v33zb")
ROUTE_FILES = MAPS[MAP]["route"]
REVERSE_FILES = MAPS[MAP]["reverse"]
UTURN_FILE = MAPS[MAP]["uturns"]

# 화면에 쓸 짧은 이름과 정류장 번호(장소 기준, 방향과 상관없이 같은 번호)
SHORT = {
    "main_gate_inner_nw": ("정문", "MAIN GATE"),
    "yangseong_se": ("양성재", "YANGSEONG"),
    "back_gate_inner_se": ("후문", "BACK GATE"),
    "lib_south_nw": ("도서관남문", "LIB SOUTH"),
    "lib_north": ("도서관북문", "LIB NORTH"),
    "middle_gate_s": ("개성재", "GAESEONG"),
    "main_gate_inner_se": ("정문", "MAIN GATE"),
    "yangseong_nw": ("양성재", "YANGSEONG"),
    "back_gate_inner_nw": ("후문", "BACK GATE"),
    "lib_south_se": ("도서관남문", "LIB SOUTH"),
    "middle_gate_n": ("개성재", "GAESEONG"),
}
PLACE_KEY = {"main_gate_inner_nw": "1", "main_gate_inner_se": "1", "yangseong_se": "2", "yangseong_nw": "2",
             "back_gate_inner_se": "3", "back_gate_inner_nw": "3", "lib_south_nw": "4", "lib_south_se": "4",
             "lib_north": "5", "middle_gate_s": "6", "middle_gate_n": "6"}
SEG_UTURN_FIELDS = ("uturn_back", "via_uturn", "uturns")


def yaw_to_q(yaw_deg):
    h = math.radians(yaw_deg) / 2.0
    return math.sin(h), math.cos(h)


class Route:
    """순환 노선. 정류장 키는 "1".."N" (도는 순서)."""

    def __init__(self, path=None, vehicle=None, uturn_path=UTURN_FILE, reverse=False):
        vehicle = vehicle or os.environ.get("SHUTTLE_VEHICLE", "sprinter")
        if vehicle not in ROUTE_FILES:
            raise ValueError(f"지도 {MAP} 에는 {vehicle} 노선이 없음 (있는 것: {list(ROUTE_FILES)}). "
                             f"옛 판은 SHUTTLE_MAP=v33d")
        if reverse or os.environ.get("SHUTTLE_DIRECTION") == "reverse":
            path = path or REVERSE_FILES[vehicle]
        path = path or os.environ.get("SHUTTLE_ROUTE") or ROUTE_FILES[vehicle]
        with open(path, encoding="utf-8") as f:
            data = load_yaml(f)
        self.path = path
        self.id = data.get("id", os.path.basename(path))
        self.locations = {}
        self.order = []
        plat_key = {}
        self.direction = data.get("direction", "forward")
        for i, s in enumerate(data["stops"], start=1):
            k = str(s.get("key") or PLACE_KEY.get(s["platform"]) or i)
            name, en = SHORT.get(s["platform"], (s["name"], s["platform"].upper()))
            g, v = s["goal"], s["via"]
            qz, qw = (g["qz"], g["qw"]) if "qz" in g else yaw_to_q(g["yaw_deg"])
            self.locations[k] = {"name": name, "en": en, "platform": s["platform"],
                                 "goal": (g["x"], g["y"], qz, qw),
                                 "via": (v["x"], v["y"], v["yaw_deg"])}
            self.order.append(k)
            plat_key[s["platform"]] = k
        self.leg_m = {}
        self.seg_vias = {}         # 구간 경유점: 정류장이 아닌데 꼭 지나야 하는 점 (v33k 구간 2 T자 삼거리)
        seg_uturns = {}
        for seg in data["segments"]:
            self.leg_m[plat_key[seg["frm"]]] = float(seg["length_m"])
            vp = []
            for v in seg.get("via_points") or []:
                yaw = v.get("yaw_deg")
                if yaw is None:
                    yaw = math.degrees(2 * math.atan2(v["qz"], v["qw"]))
                vp.append((v["x"], v["y"], yaw))
            if vp:
                self.seg_vias[plat_key[seg["frm"]]] = vp
            for f in SEG_UTURN_FIELDS:
                v = seg.get(f)
                for name in ([v] if isinstance(v, str) else (v or [])):
                    seg_uturns[name] = plat_key[seg["frm"]]
        missing = [k for k in self.order if k not in self.leg_m]
        if missing:
            raise ValueError(f"{path}: 구간 거리가 없는 정류장 {missing}")
        self.loop_m = sum(self.leg_m.values())
        self.cum_m = {k: self.loop_dist(self.order[0], k) for k in self.order}

        self.uturns = []
        if uturn_path and os.path.exists(uturn_path):
            with open(uturn_path, encoding="utf-8") as f:
                for u in (load_yaml(f) or {}).get("uturns", []):
                    after = seg_uturns.get(u["name"])          # 노선 파일 segments 의 유턴 표시가 기준
                    if after:
                        self.uturns.append({**u, "after": after,
                                            "entry": tuple(u["entry"]), "mid": tuple(u["mid"]),
                                            "exit": tuple(u["exit"])})

    # ---------- 순환 계산 ----------
    def stops_between(self, a, b):
        """a에서 b로 갈 때 중간에 지나는 정류장 (a, b 제외)"""
        o = self.order
        if a not in o or b not in o or a == b:
            return []
        ia, ib = o.index(a), o.index(b)
        return o[ia + 1:ib] if ia < ib else o[ia + 1:] + o[:ib]

    def loop_after(self, a):
        """a 다음 정류장부터 한 바퀴 돌아 a 까지 (a 를 마지막에 포함)"""
        i = self.order.index(a)
        return self.order[i + 1:] + self.order[:i + 1]

    def next_of(self, a):
        return self.loop_after(a)[0]

    def loop_dist(self, a, b):
        """a 에서 b 까지 순환 방향 차선 거리(m). a == b 면 0"""
        d, k = 0.0, a
        while k != b:
            d += self.leg_m[k]
            k = self.next_of(k)
        return d

    def waypoints(self, start, stops, goal, skip=()):
        """Autoware 에 줄 경유점 목록. start(마지막으로 지난 정류장) -> stops... -> goal 사이에
        구간 경유점을 끼움. skip = 이미 지난 (정류장, 번호). 정류장끼리 바로 이웃이 아니면(대기 칸으로 가는 끝 구간 등) 안 끼움.
        돌려줌: [(x, y, yaw), ...] (정류장 경유점 + 구간 경유점, 가는 순서)"""
        out = []
        seq = [start] + list(stops) + [goal]
        for i in range(len(seq) - 1):
            a, b = seq[i], seq[i + 1]
            if a in self.locations and b in self.locations and b == self.next_of(a):
                for j, vp in enumerate(self.seg_vias.get(a, [])):
                    if not (i == 0 and (a, j) in skip):
                        out.append(vp)
            if i + 1 < len(seq) - 1:
                out.append(self.locations[b]["via"])
        return out

    def name(self, k):
        return self.locations[k]["name"] if k in self.locations else "-"

    def __len__(self):
        return len(self.order)


PARK_FILE = os.path.join(HERE, "config", "park.yaml")


def load_park(path=PARK_FILE):
    """config/park.yaml 의 대기 칸. 없으면 None (그러면 IDLE_HOME 정류장에서 대기)"""
    if not os.path.exists(path):
        return None
    with open(path, encoding="utf-8") as f:
        p = (load_yaml(f) or {}).get("park")
    if not p:
        return None
    return {"name": p["name"], "after": str(p["after"]), "goal": tuple(p["goal"])}
