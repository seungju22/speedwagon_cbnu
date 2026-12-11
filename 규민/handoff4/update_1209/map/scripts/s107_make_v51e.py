#!/usr/bin/env python3
"""세션107 1단계: 둘러보기 전용 레이어 v5.1e = v5.1d(건물 층 고름, layers_v51d/steps_v51d.csv 단계 1) 위에 꾸밈 물체를 더한 판
v5.1d 파일·v5.1b actor 파일·v4.14·v4.17 은 읽기만. 더한 물체만 새 파일 layers_v51e/layers_v51e_extra.json 에 둠(월드에서는 v5.1d 단계 1 뒤에 c_layers.py 로 올림)
근거 규칙(사용자 지시): 자리는 OSM 면·선에서만, 현장 사진(docs/field_photos/campus_v2)은 종류·겉모양·간격 참고. OSM 근거 없는 것은 안 넣음
더한 것(4층)
- e_pine 소나무 숲: OSM way765358662 leisure=park 면 안, 둘러보기 길 40 m 안, 길 s 0~150 m(정문 ~ 정문 안쪽 교차로). 사진 05·07·11·17·19·25(정문 진입로 남서쪽 소나무 숲)
  간격 PINE_GAP m 육각 격자 + 흔들기 PINE_JIT(사진 보고 어림, 잰 값 아님). 메시는 v4.14 표 'pine'(SM_Beech x0.5) 그대로
- e_hedge 산울타리: 같은 park 면 바깥선에서 HEDGE_IN m 안쪽 선 중 차로·인도 면 HEDGE_NEAR m 안 부분(길 쪽 가장자리)을 따라 HEDGE_GAP m 마다 관목(표 'shrub'). 사진 05·11·17·19(인도 뒤 낮은 관목 줄)
- e_grass 잔디 판: OSM way472455901·472455902 landuse=grass. v4.16 은 가장 작은 판(x0.375)이 안 들어가 0장 -> 반 크기(x0.1875)까지 채움. 메시·높이는 v4.17 ground_green 과 같음
- e_ginkgo 은행나무 줄 메우기: v4.14 trees_ginkgo(테니스장 OSM way442595853·442595854 서·남 철망 따라 7 m 간격) 줄 사이 15 m 넘게 빈 곳을 7 m 간격으로. 사진 14·15
놓는 조건(모든 층 같음): 줄기(0.6 m 원, 관목은 수관 원 전체)가 차로·인도 면에서 0.5 m 밖, 수관 원(충돌 상자로 봄, 보수)이 차로 면에서 0.65 m 밖(규칙 0.3 m 보다 넓음, v4.8 ok 와 같은 수),
  Lanelet2 v3.3zb 레인렛 0.5 m 밖, 건물(OSM)·주차장·운동장 밖, 보행자 선 밖, 지금 물체(v4.14·나무 목록·v5.1b 정문)와 줄기 1.2 m·수관 50% 규칙. 잔디 판은 차로·인도 0.3 m 밖, 건물 0.2 m 밖
빼는 차례(FPS 못 넘을 때, 길에서 먼 것부터): 단계 2 = 길 30 m 넘는 것 뺌, 3 = 20 m 넘는 것, 4 = 12 m 넘는 것
출력 map/data/layers_v51e/: layers_v51e_extra.json, steps_v51e.csv, check_v51e.json, v51e_changes.json
사용: .venv-carla/bin/python map/scripts/s107_make_v51e.py
지도 좌표(x, y) = CARLA (x, -y). 데이터 (c) OpenStreetMap contributors, ODbL 1.0"""
import csv, hashlib, json, math, random, re, runpy, sys
from pathlib import Path
from shapely import wkt as WKT
from shapely.geometry import Point, Polygon, LineString, box
from shapely.affinity import rotate
from shapely.ops import unary_union
from shapely.prepared import prep
C = Path(__file__).resolve().parents[2]; sys.path.insert(0, str(C / "map/scripts"))
import s72_common as K
O = C / "map/data/layers_v51e"
assert not O.exists(), "새 판 폴더가 이미 있음(덮어쓰기 금지)"
SRC = dict(v414=C / "map/data/layers_v414/layers_v414.json", v417=C / "map/data/layers_v417/layers_v417_ground.json", v51b=C / "map/data/layers_v51b/layers_v51b.json",
           steps_v51d=C / "map/data/layers_v51d/steps_v51d.csv", trees=C / "map/data/layers_v414/trees_layout_s90f.csv", xodr=C / "map/maps/v326/cbnu_campus_v326.xodr",
           l2=C / "map/maps/v33zb/lanelet2_map.osm", osm=C / "map/data/raw/cbnu_campus.osm", tour=C / "integration/docs/tools/s104_tour.py")
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
PINE_GAP, PINE_JIT, HEDGE_IN, HEDGE_NEAR, HEDGE_GAP, GINKGO_GAP = 7.0, 1.2, 1.5, 9.0, 2.2, 7.0
S_PINE = (0.0, 150.0); NEAR = 40.0
rnd = random.Random(107)
# ---- 길(s104_tour.py KF 와 같은 점)
KF = [(297, 943), (275, 962), (325, 924), (348, 907), (378, 884), (443, 844), (504, 799), (525, 781), (563, 755), (644, 689)]
PATH = LineString(KF)
# ---- 차로·인도(도로망 v3.26, s90a overlap_all_b.py 로 집음. 출력은 이 세션 로그 폴더)
OVD = C / "integration/logs/s107/a/ov"; OVD.mkdir(parents=True, exist_ok=True)
sys.argv = ["x", str(SRC["xodr"]), str(OVD)]
g = runpy.run_path(str(C / "integration/logs/s90a/missing/overlap_all_b.py"))
DRV = unary_union([p[3] for p in g["P"] if p[2] == "driving"]); SWK = unary_union([p[3] for p in g["P"] if p[2] == "sidewalk"]); RDS = unary_union([DRV, SWK])
# ---- 레인렛(v3.3zb 전부, 보수)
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
BLD = unary_union([P for _, P, _ in ways(lambda tg: "building" in tg)])
PARK = unary_union([P for _, P, _ in ways(lambda tg: tg.get("amenity") == "parking")])
PITCH = unary_union([P for _, P, _ in ways(lambda tg: tg.get("leisure") in ("pitch", "sports_centre", "track"))])
PK = {w: P for w, P, _ in ways(lambda tg: tg.get("leisure") == "park")}
GR = {w: P for w, P, _ in ways(lambda tg: tg.get("landuse") == "grass")}
P_PARK = PK["765358662"]
# ---- 지금 물체(v5.1d 월드에 올라가는 것)
v414 = json.loads(SRC["v414"].read_text())["actors"]; v51b = json.loads(SRC["v51b"].read_text())["actors"]; v417 = json.loads(SRC["v417"].read_text())["actors"]
SKIP414 = {"deco_pit", "deco_walk", "deco_gate"}
placed = []
for a in v414:
    if a["layer"] in SKIP414 or a["kind"] in ("label", "ground") or a["layer"] in ("ground_grass", "ground_pave", "markings"): continue
    if a.get("foot_wkt"): f = WKT.loads(a["foot_wkt"])
    else: f = Point(a["x"], a["y"]).buffer(float(a.get("crown_r_m", 0.5)), 12)
    placed.append((Point(a["x"], a["y"]), f, a["layer"]))
for r in csv.DictReader(open(SRC["trees"])):
    p = Point(float(r["carla_x"]), -float(r["carla_y"])); placed.append((p, p.buffer(float(r["crown_r_m"]), 12), "trees_s90f"))
GATE = [Point(a["x"], a["y"]) for a in v51b if a["layer"] == "gate_B"]
GATEU = unary_union([p.buffer(1.0) for p in GATE])
WPU = unary_union([LineString(a["path"]) for a in v414 if a["layer"] == "walkers" and len(a.get("path", [])) > 1])
GROUND_OLD = unary_union([WKT.loads(a["foot_wkt"]) for a in v417 if a.get("foot_wkt") and Point(a["x"], a["y"]).distance(PATH) < 80])
TB = json.loads(SRC["v414"].read_text())["table"]["roles"]
def R(role): return float(TB[role]["crown_r_m"])
def ok(trunk, crown, role):
    core = crown if role == "shrub" else trunk.buffer(0.6)
    if core.distance(RDS) < 0.5: return "차로·인도 0.5 m"
    if crown.distance(DRV) < 0.65: return "수관 차로 0.65 m"
    if crown.distance(LL) < 0.5: return "레인렛 0.5 m"
    if core.intersects(BLD): return "건물"
    if trunk.buffer(1.0).intersects(PARK): return "주차장"
    if trunk.buffer(0.5).intersects(PITCH): return "운동장"
    if core.intersects(GATEU): return "정문 돌기둥"
    if not WPU.is_empty and trunk.buffer(0.6).intersects(WPU): return "보행자 선"
    for q, c, _ in placed:
        if q.distance(trunk) > 12: continue
        if q.distance(trunk) < 1.2: return "물체끼리(줄기)"
        if role != "shrub" and c.intersection(crown).area > 0.5 * min(c.area, crown.area): return "물체끼리(수관)"
    return None
acts, gaps = [], []
def add_tree(layer, role, trunk, src):
    crown = trunk.buffer(R(role), 16); w_ = ok(trunk, crown, role)
    if w_: gaps.append(dict(layer=layer, x=round(trunk.x, 2), y=round(trunk.y, 2), why=w_)); return False
    d = dict(layer=layer, kind="tree" if role != "shrub" else "shrub", source=src, bp="static.prop.mesh", mesh_path=TB[role]["mesh_path"], scale=TB[role].get("scale", 1.0),
             x=round(trunk.x, 3), y=round(trunk.y, 3), yaw_deg=round(rnd.uniform(0, 360), 1), foot_wkt=crown.simplify(0.05).wkt, crown_r_m=R(role), role=role,
             d_path=round(trunk.distance(PATH), 2), s_path=round(PATH.project(trunk), 1))
    acts.append(d); placed.append((trunk, crown, layer)); return True
NEARZ = PATH.buffer(NEAR)
def s_ok(p, s0, s1): return s0 <= PATH.project(p) <= s1 and p.distance(PATH) <= NEAR
# ---- 1) 소나무 숲(e_pine): park 765358662 안 육각 격자
SRC_PINE = "OSM way765358662 leisure=park 면 안(자리). 꾸밈 겉모양·간격: 사진 05·07·11·17·19·25 정문 진입로 남서 소나무 숲(간격 7 m 어림)"
reg = P_PARK.intersection(NEARZ); x0, y0, x1, y1 = reg.bounds; PR = prep(reg)
cand = []
j = 0; y = y0
while y <= y1:
    x = x0 + (PINE_GAP / 2 if j % 2 else 0.0)
    while x <= x1:
        p = Point(x + rnd.uniform(-PINE_JIT, PINE_JIT), y + rnd.uniform(-PINE_JIT, PINE_JIT))
        if PR.contains(p) and s_ok(p, *S_PINE): cand.append(p)
        x += PINE_GAP
    y += PINE_GAP * math.sqrt(3) / 2; j += 1
cand.sort(key=lambda p: p.distance(PATH))   # 길 가까운 것부터 자리 잡음
for p in cand: add_tree("e_pine", "pine", p, SRC_PINE)
# ---- 2) 산울타리(e_hedge): park 765358662 길 쪽 가장자리 안쪽 선
SRC_HEDGE = "OSM way765358662 leisure=park 면 길 쪽 가장자리 1.5 m 안(자리). 꾸밈 겉모양: 사진 05·11·17·19 인도 뒤 낮은 관목 줄(간격 2.2 m = 관목 지름 어림)"
# 공원 면 바깥선에서 HEDGE_IN m 안쪽 선 중 차로·인도 면 HEDGE_NEAR m 안에 있는 부분(길 쪽 가장자리)
inner = P_PARK.buffer(-HEDGE_IN)
lines = []
for gg in getattr(inner, "geoms", [inner]):
    seg = LineString(gg.exterior.coords).intersection(RDS.buffer(HEDGE_NEAR))
    for s_ in getattr(seg, "geoms", [seg]):
        if s_.geom_type == "LineString" and s_.length > 3: lines.append(s_)
for ln in lines:
    n = int(ln.length // HEDGE_GAP)
    for i in range(n + 1):
        p = ln.interpolate(i * HEDGE_GAP)
        if s_ok(p, 0.0, 135.0) and p.distance(PATH) <= 20: add_tree("e_hedge", "shrub", p, SRC_HEDGE)
# ---- 3) 잔디 판(e_grass): landuse=grass 두 곳, v4.16 quad_fill 과 같은 방식(가장 작은 판 x0.1875)
GRASS = dict(path="/Game/Carla/Static/Terrain/Town03/Box_Brush21_StaticMesh.Box_Brush21_StaticMesh", Lx=16.476, Ly=7.24, off=(-0.119, -0.345), half_z=0.216)
TOP = -0.142   # v4.17 ground_green 윗면과 같음
def quad_fill(region, s0, smin):
    big = max(getattr(region, "geoms", [region]), key=lambda q: q.area)
    q = list(big.minimum_rotated_rectangle.exterior.coords)
    e = max(((q[i], q[i + 1]) for i in range(4)), key=lambda z: math.dist(*z))
    ang = math.degrees(math.atan2(e[1][1] - e[0][1], e[1][0] - e[0][0]))
    Rr = rotate(region, -ang, origin=(0, 0)); PRr = prep(Rr); bx0, by0, bx1, by1 = Rr.bounds; out = []
    def rec(cx, cy, s):
        L_, W_ = GRASS["Lx"] * s, GRASS["Ly"] * s; cell = box(cx - L_ / 2, cy - W_ / 2, cx + L_ / 2, cy + W_ / 2)
        if PRr.contains(cell): out.append((cx, cy, s)); return
        if s / 2 >= smin - 1e-9 and PRr.intersects(cell):
            for dx in (-L_ / 4, L_ / 4):
                for dy in (-W_ / 4, W_ / 4): rec(cx + dx, cy + dy, s / 2)
    L0, W0 = GRASS["Lx"] * s0, GRASS["Ly"] * s0
    for i in range(math.ceil((bx1 - bx0) / L0)):
        for k in range(math.ceil((by1 - by0) / W0)): rec(bx0 + L0 * (i + 0.5), by0 + W0 * (k + 0.5), s0)
    ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    return [(x * ca - y * sa, x * sa + y * ca, ang, s) for x, y, s in out]
def rect(cx, cy, yaw, L_, W_):
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return Polygon([(cx + dx * c - dy * s, cy + dx * s + dy * c) for dx, dy in ((-L_ / 2, -W_ / 2), (L_ / 2, -W_ / 2), (L_ / 2, W_ / 2), (-L_ / 2, W_ / 2))])
grass_rows = []
for w in ("472455901", "472455902"):
    P = GR[w]; regg = P.difference(RDS.buffer(0.3)).difference(BLD.buffer(0.2)).difference(PARK.buffer(0.05)).difference(GROUND_OLD)
    n0 = len(acts)
    for cx, cy, yaw, s in quad_fill(regg, 0.375, 0.1875) if not regg.is_empty else []:
        ox, oy = GRASS["off"][0] * s, GRASS["off"][1] * s; yc = -yaw
        c, si = math.cos(math.radians(yc)), math.sin(math.radians(yc))
        px, pyc = cx - (ox * c - oy * si), -cy - (ox * si + oy * c)
        foot = rect(cx, cy, yaw, GRASS["Lx"] * s, GRASS["Ly"] * s)
        z = round(TOP - GRASS["half_z"] * s, 4)
        acts.append(dict(layer="e_grass", kind="ground", source=f"OSM way{w} landuse=grass 면(잔디 겉면은 꾸밈, 사진 10·11 잔디)", bp="static.prop.mesh", mesh_path=GRASS["path"], scale=round(s, 4),
                         x=round(px, 3), y=round(-pyc, 3), yaw_deg=round(yaw, 3), z=z, top_z=TOP, size_m=[round(GRASS["Lx"] * s, 3), round(GRASS["Ly"] * s, 3)],
                         foot_wkt=WKT.dumps(foot, rounding_precision=3), way=w, d_path=round(foot.centroid.distance(PATH), 2), s_path=round(PATH.project(foot.centroid), 1)))
    grass_rows.append(dict(way=w, osm_m2=round(P.area, 1), free_m2=round(regg.area, 1), tiles=len(acts) - n0, covered_m2=round(sum(WKT.loads(a["foot_wkt"]).area for a in acts[n0:]), 1)))
# ---- 4) 은행나무 줄 메우기(e_ginkgo): v4.14 tennis_row 이웃 사이 15 m 넘는 곳
SRC_GK = "v4.14 trees_ginkgo 줄(테니스장 OSM way442595853·442595854 철망 따라) 사이 빈 곳. 겉모양·간격: 사진 14·15 은행나무 줄(7 m, v4.14 줄 간격과 같음)"
gk = [(a["x"], a["y"]) for a in v414 if a["layer"] == "trees_ginkgo"]
# 철망 줄 순서: 테니스장 바깥선 위로 투영한 거리 순
TEN = unary_union([PITCH.intersection(Point(400, 890).buffer(60))]); ring = LineString(max(getattr(TEN, "geoms", [TEN]), key=lambda q: q.area).exterior.coords)
gk.sort(key=lambda p: ring.project(Point(p)))
for (ax, ay), (bx, by) in zip(gk, gk[1:]):
    d = math.dist((ax, ay), (bx, by))
    if d <= 15: continue
    n = int(round(d / GINKGO_GAP)) - 1
    for i in range(1, n + 1):
        f = i / (n + 1); add_tree("e_ginkgo", "ginkgo", Point(ax + (bx - ax) * f, ay + (by - ay) * f), SRC_GK)
# ---- 검사
def collide(a):
    f = WKT.loads(a["foot_wkt"])
    if a["kind"] == "ground": return dict(drv_03=f.distance(DRV) < 0.3, swk=f.distance(SWK) < 0.3)
    return dict(box_drv_03=f.distance(DRV) < 0.3, core_rds_05=(f if a["kind"] == "shrub" else Point(a["x"], a["y"]).buffer(0.6)).distance(RDS) < 0.5, ll_05=f.distance(LL) < 0.5)
bad = [dict(layer=a["layer"], x=a["x"], y=a["y"], **collide(a)) for a in acts if any(collide(a).values())]
cnt = {}
for a in acts: cnt[a["layer"]] = cnt.get(a["layer"], 0) + 1
gap_cnt = {}
for x in gaps: k = f'{x["layer"]}:{x["why"]}'; gap_cnt[k] = gap_cnt.get(k, 0) + 1
O.mkdir(parents=True)
for a in acts: a.setdefault("d_path", round(Point(a["x"], a["y"]).distance(PATH), 2))
(O / "layers_v51e_extra.json").write_text(json.dumps(dict(note="세션107 둘러보기 전용 레이어 v5.1e 의 더한 꾸밈 물체(v5.1d 위). 자리 OSM, 겉모양·간격 현장 사진 참고(사진은 GitHub 안 올림 폴더)", actors=acts), ensure_ascii=False))
# 단계표: v5.1d 단계 1 줄 + 더한 층(길 거리 상한)
st = list(csv.DictReader(open(SRC["steps_v51d"])))[1]
LAY = "e_pine,e_hedge,e_grass,e_ginkgo"
with open(O / "steps_v51e.csv", "w", newline="") as f:
    w = csv.writer(f); w.writerow(["step", "name", "bld_file", "bld_layers", "skip_v414", "extra_file", "extra_layers", "extra_dmax_m", "extra_n"])
    w.writerow([0, "v5.1d(더함 없음)", st["load_file"], st["load_layers"], st["skip_v414"], "-", "-", "-", 0])
    for i, dm in enumerate((None, 30.0, 20.0, 12.0)):
        n = sum(1 for a in acts if dm is None or a["d_path"] <= dm)
        w.writerow([i + 1, "v5.1e" if dm is None else f"v5.1e-{i}", st["load_file"], st["load_layers"], st["skip_v414"], "map/data/layers_v51e/layers_v51e_extra.json", LAY, dm if dm else "all", n])
chk = dict(counts=cnt, total=len(acts), gaps=gap_cnt, bad=bad, bad_n=len(bad), grass=grass_rows, hedge_lines=len(lines), pine_cand=len(cand),
           rules="줄기(0.6 m, 관목은 수관) 차로·인도 0.5 m 밖 / 수관 차로 0.65 m 밖(충돌 상자 0.3 m 규칙보다 넓음) / 레인렛 0.5 m / 건물·주차장·운동장·정문·보행자 선 / 물체끼리 줄기 1.2 m·수관 50%",
           d_path_max={k: max(a["d_path"] for a in acts if a["layer"] == k) for k in cnt})
(O / "check_v51e.json").write_text(json.dumps(chk, ensure_ascii=False, indent=1))
(O / "v51e_changes.json").write_text(json.dumps(dict(base="v5.1d(layers_v51d/steps_v51d.csv 단계 1)", script="map/scripts/s107_make_v51e.py", script_sha256=sha(__file__),
    src={k: dict(path=str(v.relative_to(C)), sha256=sha(v)) for k, v in SRC.items()}, params=dict(PINE_GAP=PINE_GAP, PINE_JIT=PINE_JIT, HEDGE_IN=HEDGE_IN, HEDGE_NEAR=HEDGE_NEAR, HEDGE_GAP=HEDGE_GAP, GINKGO_GAP=GINKGO_GAP, S_PINE=S_PINE, NEAR=NEAR, seed=107),
    added=cnt, not_added=["N13 앞 잔디·표석·관목(사진 13): OSM 면 없음", "테니스장 초록 그물 울타리(사진 15): OSM barrier 없음, 맞는 메시 시험 안 함", "인도 옆 밧줄 울타리(사진 17·19): OSM 없음",
    "가로등 더함: OSM street_lamp 0", "park 765358661 잔디 위 소나무(사진 16): 사진 한 그루뿐, 이번엔 안 넣음(보수)", "정문 돌기둥·돌담: v5.1b gate_B 84 에 이미 있음(더하지 않음)"]),
    ensure_ascii=False, indent=1))
print(json.dumps(dict(counts=cnt, total=len(acts), bad_n=len(bad), gaps=gap_cnt, grass=grass_rows), ensure_ascii=False))
