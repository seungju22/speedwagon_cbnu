#!/usr/bin/env python3
"""세션108 1단계: 둘러보기 전용 레이어 v5.1f = v5.1e 위 손질 + 캠퍼스 전역 빈 곳 채움
v5.1e 파일(layers_v51e/layers_v51e_extra.json)·v4.14·v4.17·v5.1b·OSM 은 읽기만. 출력은 새 폴더 map/data/layers_v51f/(v5.1d 단계 1 뒤에 이 파일 하나를 c_layers.py 로 올림)
layers_v51f_extra.json = v5.1e 더한 물체(e_hedge 뺌) + 아래 새 층. 그래서 v5.1e 파일 대신 이 파일 하나만 올림
바꾼 것·더한 것(사용자 결정 세션107 판단 1~3, 세션108 0단계 빈 곳 목록 integration/logs/s108/a/top30.csv·cells.csv)
- f_hedge(e_hedge 바꿈, 결정 2): 같은 산울타리 선(park 765358662 바깥선 1.5 m 안, 차로·인도 9 m 안, 길 s 0~135 m, 길 20 m 안)에
  SM_Hedge_01 x HEDGE_S(s89 measure.json: 1.6 x 1.3 x 2.0 m -> 0.8 x 0.65 x 1.0 m) 를 HEDGE_GAP m 마다(빽빽한 다듬은 울타리, 사진 17·19)
- f_wood 숲(빈 곳 목록 숲 면): OSM natural=wood 면(way378419076 등) 중 맨땅(차로·인도·건물·지면 판 밖) 에 소나무(v4.14 표 pine) 육각 격자 WOOD_GAP m.
  노선·둘러보기 길에서 WOOD_SEEN m 안 칸만(먼 칸은 덜 채움). 사진 30·33·35·43 숲 오르막(겉모양 참고)
- f_green 잔디 판: OSM 잔디 갈래 면(landuse=grass·meadow·farmland, leisure=park·garden·common, natural=grassland, 잔디 운동장) 맨땅에 Box_Brush21 판(v4.17 ground_green 과 같은 메시·윗면 -0.142),
  v4.16 가장 작은 판(x0.375)보다 작은 x0.1875 까지
- f_pave 포장 판(첫 시도 뒤 뺌, PAVE=False): OSM amenity=parking·포장 운동장(테니스·농구·surface 포장)·놀이터 맨땅에 Plane 판(v4.17 ground_pave2 와 같은 메시·윗면 -0.142), 가장 작은 판 1 m(v4.16 은 2 m)
- f_n13 N13 앞 꾸밈(사진 근거, 결정 3): N13(way446440341) 앞(둘러보기 길 쪽) 20 m 안 맨땅에 잔디 판 + 표석 하나(SM_Stone_1 x0.09, 약 1.8 x 1.7 x 2.0 m) + 둥근 관목(SM_Bush_M_v1) 4.
  OSM 면은 없음 -> '꾸밈(사진 근거)', 근거 사진 13
- N2 높이(결정 1): OSM building:levels 8(v4.17 배치표 32.0 m, 가정값 아님) -> (나) 아님. 높이 안 바꿈. 사진 14 에서 센 층수 7~8 과 맞음
- 테니스장 그물 울타리·인도 밧줄 울타리(결정 3): 크기 잰 메시 없음(SM_WireFence 등 s84 목록에만) -> 이번엔 안 넣음. 3b 에서 크기만 잼
놓는 조건(모든 세운 물체): 줄기 0.6 m 원(관목·표석은 몸 전체)이 차로·인도 0.5 m 밖, 수관 원(충돌 상자로 봄)이 차로 0.65 m 밖, Lanelet2 v3.3zb 레인렛 0.5 m 밖,
  건물·주차장·운동장·정문 돌기둥·보행자 선 밖, 지금 물체와 줄기 1.2 m·수관 50%. 판은 차로·인도 0.3 m·건물 0.2 m·지금 판 밖, 캠퍼스 경계 안
빼는 차례(FPS 못 넘을 때, 둘러보기 길에서 먼 새 물체부터): steps_v51f.csv 단계 2 = 길 150 m 넘는 새 물체 뺌, 3 = 80 m, 4 = 40 m(v5.1e 몫은 그대로)
출력 map/data/layers_v51f/: layers_v51f_extra.json, steps_v51f.csv, check_v51f.json, v51f_changes.json, cells_filled.csv
사용: .venv-carla/bin/python map/scripts/s108_make_v51f.py
지도 좌표(x, y) = CARLA (x, -y). 데이터 (c) OpenStreetMap contributors, ODbL 1.0"""
import csv, hashlib, json, math, random, re, runpy, sys, xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path
from shapely import wkt as WKT
from shapely.geometry import Point, Polygon, LineString, box
from shapely.affinity import rotate
from shapely.ops import unary_union, linemerge, polygonize
from shapely.prepared import prep
from shapely.strtree import STRtree
C = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(C / "map/scripts"))
import s72_common as K
O = C / "map/data/layers_v51f"
assert not O.exists(), "새 판 폴더가 이미 있음(덮어쓰기 금지)"
SRC = dict(v51e=C / "map/data/layers_v51e/layers_v51e_extra.json", v414=C / "map/data/layers_v414/layers_v414.json", v417=C / "map/data/layers_v417/layers_v417_ground.json",
           v51b=C / "map/data/layers_v51b/layers_v51b.json", steps_v51e=C / "map/data/layers_v51e/steps_v51e.csv", trees=C / "map/data/layers_v414/trees_layout_s90f.csv",
           xodr=C / "map/maps/v326/cbnu_campus_v326.xodr", l2=C / "map/maps/v33zb/lanelet2_map.osm", osm=C / "map/data/raw/cbnu_campus.osm",
           route=C / "integration/logs/i5_track_s99cL3_cl.csv", cells=C / "integration/logs/s108/a/cells.csv", measure=C / "integration/logs/s89/carla/measure.json",
           bld417=C / "map/data/layers_v417/buildings_layout_v417.csv")
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
HEDGE_S, HEDGE_GAP, HEDGE_IN, HEDGE_NEAR = 0.5, 0.75, 1.5, 9.0
WOOD_GAP, WOOD_JIT, WOOD_SEEN = 7.0, 1.2, 120.0
FILL_SEEN = 120.0      # 판도 노선·둘러보기 길 이 거리 안만
rnd = random.Random(108)
KF = [(297, 943), (275, 962), (325, 924), (348, 907), (378, 884), (443, 844), (504, 799), (525, 781), (563, 755), (644, 689)]
PATH = LineString(KF)
tr = list(csv.DictReader(open(SRC["route"]))); ROUTE = LineString([(float(r["x"]), -float(r["y"])) for r in tr[::20]])
SEENZ = lambda d: unary_union([PATH.buffer(d), ROUTE.buffer(d)])
MEAS = json.loads(SRC["measure"].read_text())["meshes"]
# ---- 경계
root = ET.parse(K.OSM_RAW).getroot()
rel = [r for r in root.iter("relation") if r.get("id") == "6705106"][0]
outer = [LineString([K.osm_xy(i) for i in K.WAYS[m.get("ref")][0] if i in K.NODES]) for m in rel.iter("member")
         if m.get("type") == "way" and m.get("role") in ("outer", "") and m.get("ref") in K.WAYS]
B = unary_union(list(polygonize(linemerge(unary_union(outer)))))
# ---- 차로·인도(v3.26)
OVD = C / "integration/logs/s108/a/ov"; OVD.mkdir(parents=True, exist_ok=True)
sys.argv = ["x", str(SRC["xodr"]), str(OVD)]
g = runpy.run_path(str(C / "integration/logs/s90a/missing/overlap_all_b.py"))
DRV = unary_union([p[3] for p in g["P"] if p[2] == "driving"]); SWK = unary_union([p[3] for p in g["P"] if p[2] == "sidewalk"]); RDS = unary_union([DRV, SWK])
# ---- 레인렛
t = SRC["l2"].read_text()
N = {k: (float(x), float(y)) for k, x, y in re.findall(r'<node id="(\d+)"[^>]*>\s*<tag k="ele" v="[-\d.]+" />\s*<tag k="local_x" v="([-\d.]+)" />\s*<tag k="local_y" v="([-\d.]+)" />', t)}
Wy = {k: re.findall(r'<nd ref="(\d+)" />', b) for k, b in re.findall(r'<way id="(\d+)"[^>]*>\n(.*?)</way>', t, re.S)}
lls = []
for b in re.findall(r'<relation id="\d+"[^>]*>\n(.*?)</relation>', t, re.S):
    if '<tag k="type" v="lanelet" />' not in b: continue
    m = {r: ref for ref, r in re.findall(r'<member type="way" ref="(\d+)" role="(\w+)" />', b)}
    if "left" not in m or "right" not in m: continue
    Lp = [N[n] for n in Wy[m["left"]] if n in N]; Rp = [N[n] for n in Wy[m["right"]] if n in N]
    if len(Lp) < 2 or len(Rp) < 2: continue
    if math.dist(Lp[0], Rp[0]) > math.dist(Lp[-1], Rp[0]): Lp = Lp[::-1]
    lls.append(Polygon(Lp + Rp[::-1]).buffer(0))
LL = unary_union(lls)
# ---- OSM 면
def ways(pred): return [(w, Polygon(p).buffer(0), tg) for w, p, tg in K.osm_ways(pred) if len(p) >= 4]
BLL = ways(lambda tg: "building" in tg); BLD = unary_union([P for _, P, _ in BLL])
PARK = unary_union([P for _, P, _ in ways(lambda tg: tg.get("amenity") == "parking")])
PITCH = unary_union([P for _, P, _ in ways(lambda tg: tg.get("leisure") in ("pitch", "sports_centre", "track"))])
PK = {w: P for w, P, _ in ways(lambda tg: tg.get("leisure") == "park")}
WOOD = [(w, P) for w, P, tg in ways(lambda tg: tg.get("natural") in ("wood",) or tg.get("landuse") == "forest")]
def kind_of(tg):   # s94_ground_v416.py kind_of 와 같음
    lu, le, am, na = tg.get("landuse"), tg.get("leisure"), tg.get("amenity"), tg.get("natural")
    if am == "parking": return "pave", "amenity=parking"
    if le == "pitch":
        sp = tg.get("sport", ""); sf = tg.get("surface", "")
        if sp in ("tennis", "basketball") or sf in ("ground", "dirt", "asphalt", "concrete", "paved", "clay"): return "pave", f"leisure=pitch {sp} {sf}".strip()
        return "grass", f"leisure=pitch {sp} {sf}".strip()
    if le in ("playground", "fitness_station"): return "pave", f"leisure={le}"
    if le in ("park", "common", "garden"): return "grass", f"leisure={le}"
    if lu in ("grass", "farmland", "meadow", "village_green"): return "grass", f"landuse={lu}"
    if na == "grassland": return "grass", "natural=grassland"
    return None, None
AREAS = []
for w, p, tg in K.osm_ways(lambda t: any(k in t for k in ("landuse", "leisure", "amenity", "natural")) and "building" not in t):
    if len(p) < 4 or p[0] != p[-1]: continue
    kd, why = kind_of(tg)
    if kd: AREAS.append((kd, why, w, Polygon(p).buffer(0).intersection(B)))
# ---- 지금 물체·판(v5.1e 월드)
v414 = json.loads(SRC["v414"].read_text())["actors"]; v51b = json.loads(SRC["v51b"].read_text())["actors"]; v417 = json.loads(SRC["v417"].read_text())["actors"]
v51e = json.loads(SRC["v51e"].read_text())["actors"]
def rect(cx, cy, yaw, L_, W_):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return Polygon([(cx + dx * c - dy * s, cy + dx * s + dy * c) for dx, dy in ((-L_ / 2, -W_ / 2), (L_ / 2, -W_ / 2), (L_ / 2, W_ / 2), (-L_ / 2, W_ / 2))])
GP = []
for a in v414:
    if a["layer"] == "ground_lot": GP.append(rect(a["x"], a["y"], a["yaw_deg"], a.get("scale", 4.0), a.get("scale", 4.0)))
    elif a["layer"] in ("ground_grass", "ground_pave") and a.get("foot_wkt"): GP.append(WKT.loads(a["foot_wkt"]))
for a in v417 + [a for a in v51e if a["kind"] == "ground"]:
    if a.get("foot_wkt"): GP.append(WKT.loads(a["foot_wkt"]))
GPU = unary_union(GP)
SKIP414 = {"deco_pit", "deco_walk", "deco_gate"}
placed = []
for a in v414:
    if a["layer"] in SKIP414 or a["kind"] in ("label", "ground") or a["layer"] in ("ground_grass", "ground_pave", "markings", "ground_lot", "labels", "walkers"): continue
    f = WKT.loads(a["foot_wkt"]) if a.get("foot_wkt") else Point(a["x"], a["y"]).buffer(float(a.get("crown_r_m", 0.5)), 12)
    placed.append((Point(a["x"], a["y"]), f))
for r in csv.DictReader(open(SRC["trees"])):
    p = Point(float(r["carla_x"]), -float(r["carla_y"])); placed.append((p, p.buffer(float(r["crown_r_m"]), 12)))
for a in v51e:
    if a["kind"] != "ground" and a["layer"] != "e_hedge": placed.append((Point(a["x"], a["y"]), WKT.loads(a["foot_wkt"])))
GATEU = unary_union([Point(a["x"], a["y"]).buffer(1.0) for a in v51b if a["layer"] == "gate_B"])
WPU = unary_union([LineString(a["path"]) for a in v414 if a["layer"] == "walkers" and len(a.get("path", [])) > 1])
TB = json.loads(SRC["v414"].read_text())["table"]["roles"]
PT = STRtree([q for q, _ in placed]); PDYN = []
def near_placed(p, r=12):
    out = [placed[i] for i in PT.query(p.buffer(r))]; out += [z for z in PDYN if z[0].distance(p) <= r]; return out
def ok(trunk, crown, solid):
    core = crown if solid else trunk.buffer(0.6)
    if not B.contains(trunk): return "경계 밖"
    if core.distance(RDS) < 0.5: return "차로·인도 0.5 m"
    if crown.distance(DRV) < 0.65: return "수관 차로 0.65 m"
    if crown.distance(LL) < 0.5: return "레인렛 0.5 m"
    if core.intersects(BLD): return "건물"
    if trunk.buffer(1.0).intersects(PARK): return "주차장"
    if trunk.buffer(0.5).intersects(PITCH): return "운동장"
    if core.intersects(GATEU): return "정문 돌기둥"
    if not WPU.is_empty and trunk.buffer(0.6).intersects(WPU): return "보행자 선"
    for q, c in near_placed(trunk):
        if q.distance(trunk) < (0.5 if solid else 1.2): return "물체끼리(줄기)"
        if not solid and c.intersection(crown).area > 0.5 * min(c.area, crown.area): return "물체끼리(수관)"
    return None
acts, gaps = [], []
def add_obj(layer, kind, mesh_path, scale, r_crown, trunk, src, solid=False, z=None, foot=None, cell=None):
    crown = foot if foot is not None else trunk.buffer(r_crown, 16); w_ = ok(trunk, crown, solid)
    if w_: gaps.append(dict(layer=layer, x=round(trunk.x, 2), y=round(trunk.y, 2), why=w_)); return False
    d = dict(layer=layer, kind=kind, source=src, bp="static.prop.mesh", mesh_path=mesh_path, scale=scale, x=round(trunk.x, 3), y=round(trunk.y, 3),
             yaw_deg=round(rnd.uniform(0, 360), 1), foot_wkt=crown.simplify(0.05).wkt, crown_r_m=r_crown, d_path=round(trunk.distance(PATH), 2), s_path=round(PATH.project(trunk), 1),
             d_route=round(trunk.distance(ROUTE), 1))
    if z is not None: d["z"] = z
    if cell: d["cell"] = cell
    acts.append(d); PDYN.append((trunk, crown)); return True
cells = list(csv.DictReader(open(SRC["cells"])))
CELLB = [(r["cell"], box(float(r["cx"]) - 20, float(r["cy"]) - 20, float(r["cx"]) + 20, float(r["cy"]) + 20)) for r in cells]
CT = STRtree([b_ for _, b_ in CELLB])
def cell_of(p):
    for i in CT.query(p):
        if CELLB[i][1].contains(p): return CELLB[i][0]
    return None
# ---- 0) v5.1e 몫(e_hedge 뺌) 그대로
keep = [dict(a) for a in v51e if a["layer"] != "e_hedge"]
# ---- 1) f_hedge
HP = MEAS["SM_Hedge_01"]["path"]; H_R = round(max(MEAS["SM_Hedge_01"]["bbox_ext"][:2]) * HEDGE_S, 3)
SRC_HEDGE = f"OSM way765358662 leisure=park 면 길 쪽 가장자리 {HEDGE_IN} m 안(자리, v5.1e e_hedge 와 같은 선). 메시 SM_Hedge_01 x{HEDGE_S}(다듬은 낮은 울타리, 결정 2). 겉모양: 사진 17·19"
P_PARK = PK["765358662"]; inner = P_PARK.buffer(-HEDGE_IN); lines = []
for gg in getattr(inner, "geoms", [inner]):
    seg = LineString(gg.exterior.coords).intersection(RDS.buffer(HEDGE_NEAR))
    for s_ in getattr(seg, "geoms", [seg]):
        if s_.geom_type == "LineString" and s_.length > 3: lines.append(s_)
NEARZ = PATH.buffer(40)
for ln in lines:
    n = int(ln.length // HEDGE_GAP)
    for i in range(n + 1):
        p = ln.interpolate(i * HEDGE_GAP)
        if 0 <= PATH.project(p) <= 135 and p.distance(PATH) <= 20:
            # 줄 방향으로 돌림(울타리처럼 이어지게)
            q = ln.interpolate(min(ln.length, i * HEDGE_GAP + 0.1)); yaw = math.degrees(math.atan2(q.y - p.y, q.x - p.x))
            if add_obj("f_hedge", "shrub", HP, HEDGE_S, H_R, p, SRC_HEDGE, solid=True, cell=cell_of(p)): acts[-1]["yaw_deg"] = round(yaw, 1)
# ---- 2) f_wood: 숲 면 맨땅
BARE = None  # 칸마다 따로 셈(큰 합집합 피함)
SEEN_W = SEENZ(WOOD_SEEN)
wood_rows = []
for w, P in WOOD:
    reg = P.intersection(B).intersection(SEEN_W)
    if reg.is_empty: continue
    reg = reg.difference(RDS.buffer(1.0)).difference(BLD.buffer(1.0)).difference(PARK.buffer(1.0)).difference(PITCH.buffer(0.5))
    PR = prep(reg); x0, y0, x1, y1 = reg.bounds; cand = []; j = 0; y = y0
    while y <= y1:
        x = x0 + (WOOD_GAP / 2 if j % 2 else 0.0)
        while x <= x1:
            p = Point(x + rnd.uniform(-WOOD_JIT, WOOD_JIT), y + rnd.uniform(-WOOD_JIT, WOOD_JIT))
            if PR.contains(p): cand.append(p)
            x += WOOD_GAP
        y += WOOD_GAP * math.sqrt(3) / 2; j += 1
    cand.sort(key=lambda p: min(p.distance(PATH), p.distance(ROUTE)))
    n0 = len(acts)
    src = f"OSM way{w} natural=wood 면 안 맨땅(자리). 소나무 겉모양·간격 {WOOD_GAP} m: 사진 30·33·35·43 숲(어림)"
    for p in cand: add_obj("f_wood", "tree", TB["pine"]["mesh_path"], TB["pine"].get("scale", 1.0), float(TB["pine"]["crown_r_m"]), p, src, cell=cell_of(p))
    wood_rows.append(dict(way=w, osm_m2=round(P.intersection(B).area), seen_m2=round(reg.area), cand=len(cand), placed=len(acts) - n0))
# ---- 3) 판(f_green·f_pave): 잔디·포장 면 맨땅
GRASS = dict(path="/Game/Carla/Static/Terrain/Town03/Box_Brush21_StaticMesh.Box_Brush21_StaticMesh", Lx=16.476, Ly=7.24, off=(-0.119, -0.345), half_z=0.216)
PLANE = dict(path="/Engine/BasicShapes/Plane.Plane", Lx=1.0, Ly=1.0, off=(0.0, 0.0), half_z=0.0)
TOP = -0.142
def quad_fill(region, mesh, s0, smin):
    out = []
    for big in sorted(getattr(region, "geoms", [region]), key=lambda q: -q.area):
        if big.area < (mesh["Lx"] * smin) * (mesh["Ly"] * smin): continue
        q = list(big.minimum_rotated_rectangle.exterior.coords)
        e = max(((q[i], q[i + 1]) for i in range(4)), key=lambda z: math.dist(*z))
        ang = math.degrees(math.atan2(e[1][1] - e[0][1], e[1][0] - e[0][0]))
        Rr = rotate(big, -ang, origin=(0, 0)); PRr = prep(Rr); bx0, by0, bx1, by1 = Rr.bounds; loc = []
        def rec(cx, cy, s):
            L_, W_ = mesh["Lx"] * s, mesh["Ly"] * s; cellb = box(cx - L_ / 2, cy - W_ / 2, cx + L_ / 2, cy + W_ / 2)
            if PRr.contains(cellb): loc.append((cx, cy, s)); return
            if s / 2 >= smin - 1e-9 and PRr.intersects(cellb):
                for dx in (-L_ / 4, L_ / 4):
                    for dy in (-W_ / 4, W_ / 4): rec(cx + dx, cy + dy, s / 2)
        L0, W0 = mesh["Lx"] * s0, mesh["Ly"] * s0
        for i in range(math.ceil((bx1 - bx0) / L0)):
            for k in range(math.ceil((by1 - by0) / W0)): rec(bx0 + L0 * (i + 0.5), by0 + W0 * (k + 0.5), s0)
        ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        out += [(x * ca - y * sa, x * sa + y * ca, ang, s) for x, y, s in loc]
    return out
def add_plate(layer, mesh, cx, cy, yaw, s, src, extra):
    ox, oy = mesh["off"][0] * s, mesh["off"][1] * s; yc = -yaw
    c, si = math.cos(math.radians(yc)), math.sin(math.radians(yc))
    px, pyc = cx - (ox * c - oy * si), -cy - (ox * si + oy * c)
    foot = rect(cx, cy, yaw, mesh["Lx"] * s, mesh["Ly"] * s)
    z = round(TOP - mesh["half_z"] * s, 4) if mesh is GRASS else TOP
    d = dict(layer=layer, kind="ground", source=src, bp="static.prop.mesh", mesh_path=mesh["path"], scale=round(s, 4), x=round(px, 3), y=round(-pyc, 3), yaw_deg=round(yaw, 3),
             z=z, top_z=TOP, size_m=[round(mesh["Lx"] * s, 3), round(mesh["Ly"] * s, 3)], foot_wkt=WKT.dumps(foot, rounding_precision=3),
             d_path=round(foot.centroid.distance(PATH), 2), s_path=round(PATH.project(foot.centroid), 1), d_route=round(foot.centroid.distance(ROUTE), 1), cell=cell_of(foot.centroid))
    d.update(extra); acts.append(d); return foot
FORB = unary_union([RDS.buffer(0.3), BLD.buffer(0.2), GPU.buffer(0.05)])
SEEN_F = SEENZ(FILL_SEEN)
plate_rows = []; newplates = []
# 첫 시도(세션108): f_pave 1 m 판 686장이 맨땅 2,437 m2 중 686 m2(주차장 가장자리 띠)만 덮음 -> actor 대비 효과 작아 뺌(PAVE=False). v4.16·v4.17 2 m 이상 판은 그대로
PAVE = False
for want, mesh, s0, smin, lay in ((("pave", PLANE, 16.0, 1.0, "f_pave"),) if PAVE else ()) + (("grass", GRASS, 1.5, 0.1875, "f_green"),):
    for kd, why, w, P in [z for z in AREAS if z[0] == want]:
        if P.area < 4 or not P.intersects(SEEN_F): continue
        reg = P.intersection(SEEN_F).difference(FORB)
        if newplates: reg = reg.difference(unary_union(newplates).buffer(0.05))
        if reg.area < 1.0: continue
        n0 = len(acts); cov = 0.0
        for cx, cy, yaw, s in quad_fill(reg, mesh, s0, smin):
            f = add_plate(lay, mesh, cx, cy, yaw, s, f"OSM way{w} {why} 면 맨땅(v4.16·v4.17 판이 못 덮은 곳, {'잔디' if want == 'grass' else '포장·흙'} 겉면은 꾸밈)", dict(way=w)); cov += f.area; newplates.append(f)
        if len(acts) > n0: plate_rows.append(dict(layer=lay, way=w, tag=why, free_m2=round(reg.area, 1), tiles=len(acts) - n0, covered_m2=round(cov, 1)))
# ---- 4) f_n13: N13 앞 잔디 판 + 표석 + 둥근 관목(사진 13)
N13 = [P for w, P, _ in BLL if w == "446440341"][0]
SRC13 = "꾸밈(사진 근거): 사진 cbnu_1124_13.jpg N13 앞 잔디·표석·둥근 관목. OSM 면 없음, 자리는 N13(way446440341) 앞 20 m 안 맨땅(차로·인도·건물·지금 판 밖)"
front = N13.buffer(20).difference(N13).intersection(PATH.buffer(45))
reg13 = front.difference(FORB)
if newplates: reg13 = reg13.difference(unary_union(newplates).buffer(0.05))
n13p = []
for cx, cy, yaw, s in quad_fill(reg13, GRASS, 0.75, 0.1875): n13p.append(add_plate("f_n13", GRASS, cx, cy, yaw, s, SRC13, dict(way="-")))
lawn = unary_union(n13p) if n13p else Polygon()
if not lawn.is_empty:
    big = max(getattr(lawn, "geoms", [lawn]), key=lambda q: q.area)
    # 표석: 잔디 판 안, 길에 가장 가까우면서 차로·인도 1.5 m 밖인 점
    pts = [Point(x, y) for x in range(int(big.bounds[0]), int(big.bounds[2]) + 1) for y in range(int(big.bounds[1]), int(big.bounds[3]) + 1)]
    pts = [p for p in pts if big.buffer(-1.2).contains(p) and p.distance(RDS) > 1.5]
    pts.sort(key=lambda p: p.distance(PATH))
    SP = MEAS["SM_Stone_1"]; SS = 0.09
    for p in pts:
        foot = Point(p.x, p.y).buffer(max(SP["bbox_ext"][:2]) * SS + 0.1, 12)
        if add_obj("f_n13", "stone", SP["path"], SS, round(max(SP["bbox_ext"][:2]) * SS, 2), p, SRC13 + " 표석 SM_Stone_1 x0.09", solid=True, z=TOP, foot=foot, cell=cell_of(p)): break
    BP = MEAS["SM_Bush_M_v1"]; nb = 0
    for p in pts[::7]:
        if nb >= 4: break
        if add_obj("f_n13", "shrub", BP["path"], 1.0, BP["crown_r_p95"], p, SRC13 + " 둥근 관목 SM_Bush_M_v1", solid=True, z=TOP, cell=cell_of(p)): nb += 1
# ---- 검사
def collide(a):
    f = WKT.loads(a["foot_wkt"])
    if a["kind"] == "ground": return dict(drv_03=f.distance(DRV) < 0.3, swk_03=f.distance(SWK) < 0.3)
    core = f if a["kind"] in ("shrub", "stone") else Point(a["x"], a["y"]).buffer(0.6)
    return dict(box_drv_03=f.distance(DRV) < 0.3, core_rds_05=core.distance(RDS) < 0.5, ll_05=f.distance(LL) < 0.5)
bad = [dict(layer=a["layer"], x=a["x"], y=a["y"], **collide(a)) for a in acts if any(collide(a).values())]
cnt = Counter(a["layer"] for a in acts); gap_cnt = Counter(f'{x["layer"]}:{x["why"]}' for x in gaps)
O.mkdir(parents=True)
allacts = keep + acts
(O / "layers_v51f_extra.json").write_text(json.dumps(dict(note="세션108 둘러보기 전용 레이어 v5.1f 의 더한 꾸밈 물체(v5.1d 위, v5.1e 몫 포함·e_hedge 는 f_hedge 로 바꿈). 자리 OSM(꾸밈(사진 근거)는 source 에 표시), 겉모양 현장 사진 참고(사진은 GitHub 안 올림 폴더)", actors=allacts), ensure_ascii=False))
st = list(csv.DictReader(open(SRC["steps_v51e"])))[0]
NEW = sorted(cnt); LAY = ",".join(sorted({a["layer"] for a in allacts}))
with open(O / "steps_v51f.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["step", "name", "bld_file", "bld_layers", "skip_v414", "extra_file", "extra_layers", "new_dmax_m", "extra_n"])
    w.writerow([0, "v5.1d(더함 없음)", st["bld_file"], st["bld_layers"], st["skip_v414"], "-", "-", "-", 0])
    for i, dm in enumerate((None, 150.0, 80.0, 40.0)):
        n = len(keep) + sum(1 for a in acts if dm is None or a["d_path"] <= dm)
        w.writerow([i + 1, "v5.1f" if dm is None else f"v5.1f-{i}", st["bld_file"], st["bld_layers"], st["skip_v414"], "map/data/layers_v51f/layers_v51f_extra.json", LAY, dm if dm else "all", n])
# 칸별 채움
fill = Counter(a.get("cell") for a in acts if a.get("cell"))
with open(O / "cells_filled.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["cell", "new_n", "by_layer"])
    for c_, n in fill.most_common():
        w.writerow([c_, n, " ".join(f"{k}:{v}" for k, v in Counter(a["layer"] for a in acts if a.get("cell") == c_).items())])
chk = dict(counts_new=cnt, new_total=len(acts), kept_v51e=len(keep), total_extra=len(allacts), v51e_total=len(v51e), gaps=gap_cnt, bad=bad, bad_n=len(bad),
           wood=wood_rows, plates=plate_rows, hedge_lines=len(lines), cells_filled=len(fill),
           rules="줄기(0.6 m, 관목·표석은 몸) 차로·인도 0.5 m 밖 / 수관 차로 0.65 m 밖(충돌 상자 0.3 m 규칙보다 넓음) / 레인렛 0.5 m / 건물·주차장·운동장·정문·보행자 선 / 물체끼리 줄기 1.2 m(관목 0.5 m)·수관 50% / 판 차로·인도 0.3 m·건물 0.2 m",
           d_path_max={k: max(a["d_path"] for a in acts if a["layer"] == k) for k in cnt})
(O / "check_v51f.json").write_text(json.dumps(chk, ensure_ascii=False, indent=1))
(O / "v51f_changes.json").write_text(json.dumps(dict(base="v5.1e(layers_v51e/layers_v51e_extra.json, e_hedge 뺌) + v5.1d(steps_v51d.csv 단계 1)", script="map/scripts/s108_make_v51f.py", script_sha256=sha(__file__),
    src={k: dict(path=str(v.relative_to(C)), sha256=sha(v)) for k, v in SRC.items()},
    params=dict(HEDGE_S=HEDGE_S, HEDGE_GAP=HEDGE_GAP, HEDGE_IN=HEDGE_IN, HEDGE_NEAR=HEDGE_NEAR, WOOD_GAP=WOOD_GAP, WOOD_JIT=WOOD_JIT, WOOD_SEEN=WOOD_SEEN, FILL_SEEN=FILL_SEEN, seed=108),
    removed=dict(e_hedge=sum(1 for a in v51e if a["layer"] == "e_hedge")), added=cnt,
    not_changed=["N2 높이: OSM building:levels 8(32.0 m, v4.17 배치표). 가정값 아님 -> 결정 1 (나) 해당 없음. 사진 14 층수 7~8 과 맞음",
                 "테니스장 그물 울타리(사진 15)·인도 밧줄 울타리(사진 17·19): 크기 잰 메시 없음, 이번엔 안 넣음(3b 에서 SM_WireFence 등 크기만 잼)",
                 "OSM 면 없는 맨땅(빈 곳 목록 상위 칸 대부분): 근거 없어 안 채움"]), ensure_ascii=False, indent=1))
print(json.dumps(dict(new=cnt, new_total=len(acts), kept=len(keep), total_extra=len(allacts), bad_n=len(bad), gaps=dict(gap_cnt.most_common(8)), wood=wood_rows, cells_filled=len(fill)), ensure_ascii=False))
