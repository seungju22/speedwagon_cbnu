#!/usr/bin/env python3
"""세션97 B1a·B1b: 건물 전수 조사 + 건물 레이어 새 판 v5.0(바닥 모양 그대로, 겉모양 A = 회색 정육면체 상자)
B1a 전수 조사
- 캠퍼스 경계 = OSM relation 6705106(amenity=university, 충북대학교) 바깥 고리. 그 안(중심 기준, 세션94 목록과 같은 법) OSM building way 전부
  (이 OSM 받은 파일에 building relation 은 0)
- 수, 이름 있는 수, 번호 있는 수(ref 태그 또는 이름 괄호 번호), 층수 태그 있는 수, 지금 레이어(v4.17 배치표 1·2순위)에 놓인 수, 빠진 건물 목록
- 놓인 건물: 배치표 상자(같은 way 의 part 합) 대 OSM 다각형. 중심 거리, 덮음(상자∩다각형 / 다각형), 넘침(상자-다각형 / 상자), IoU
B1b 바닥 모양 그대로
- 다각형을 주축(최소 넓이 둘레 사각형 긴 변)으로 돌려 0.5m 칸으로 나누고, 차도·인도 다각형(도로망 v3.26) + 0.5m 를 뺀 칸만 씀(걸리는 부분만 깎음, 넓이 기록)
- 직사각형을 하나씩 고름(욕심법): 남은 칸을 가장 많이 덮는 '안쪽 칸만으로 된 극대 직사각형'. 짧은 변 MINSIDE(기본 3.0m) 이상
- 멈춤: IoU(직사각형 합 대 깎은 바닥) >= 0.95, 또는 건물당 최대 개수(바닥 넓이 < 300m2: 4, < 2000m2: 8, 그 밖 12). 상한에서 IoU 0.90 밑이면 상한을 한 번 두 배로
- 높이 = OSM building:levels x 4.0m, 태그 없으면 3층 12.0m(가정값). 사용자 지시 세션97
- 겉모양 A: 직사각형마다 정육면체(GroundCube, 세 축 같은 배율) 쌓기(place_campus_layers.cube_plan·spread 와 같은 법, 바깥 치수 = 직사각형 x 높이)
- 건물 점 지움 다각형 새 판: 직사각형마다 한 변 min(L, W) 정사각형을 겹쳐 덮음(s69_building_rects.json 과 같은 꼴, 높이와 무관)
출력 map/data/layers_v50/: census_s97.json·csv, missing_s97.csv, placed_vs_osm_s97.csv, rects_v50.csv, layers_v50.json(c_layers.py 꼴, layer bld50),
      building_rects_v50.json(점 지움), layers_v50_check.json, layers_v50_changes.json
지도 좌표(x, y) = CARLA (x, -y). 데이터 (c) OpenStreetMap contributors, ODbL 1.0
사용: .venv-carla/bin/python map/scripts/s97_buildings_v50.py <lanes_v326.json>"""
import csv, hashlib, json, math, re, sys, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import s72_common as K
import place_campus_layers as pcl
from shapely import wkt as W
from shapely.affinity import rotate
from shapely.geometry import LineString, Polygon, box
from shapely.ops import linemerge, polygonize, unary_union
from shapely.strtree import STRtree

C = K.C; OUT = K.BASE / "data/layers_v50"; OUT.mkdir(exist_ok=True)
FLOOR_M, DEF_LEVELS, CLEAR, CELL = 4.0, 3, 0.5, 0.5
MINSIDE = float(__import__("os").environ.get("MINSIDE", "3.0"))   # 짧은 변 하한. 1.5m 시험에서 얇은 조각이 정육면체 수를 크게 늘림(7,129, 짧은 변 3m 밑 조각 몫 2,795)
LAY1 = K.BASE / "data/layers_v417/buildings_layout_v417.csv"; LAY2 = K.BASE / "data/layers_v417/buildings_layout_tier2_v417.csv"
LANES = Path(sys.argv[1])
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else OUT; OUT.mkdir(exist_ok=True)
def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def nmax(area): return 4 if area < 300 else (8 if area < 2000 else 12)

# 경계
root = ET.parse(K.OSM_RAW).getroot()
rel = [r for r in root.iter("relation") if r.get("id") == "6705106"][0]
outer = []
for m in rel.iter("member"):
    if m.get("type") == "way" and m.get("role") in ("outer", "") and m.get("ref") in K.WAYS:
        pts = [K.osm_xy(i) for i in K.WAYS[m.get("ref")][0] if i in K.NODES]
        if len(pts) > 1: outer.append(LineString(pts))
B = unary_union(list(polygonize(linemerge(unary_union(outer)))))

def levels_of(tg):
    v = (tg.get("building:levels") or "").strip()
    try:
        n = float(v)
        if n > 0: return n, "OSM"
    except ValueError: pass
    return float(DEF_LEVELS), "가정값"

# 지금 배치(레이어 v4.17 = v2 건물 1·2순위 배치표)
placed = {}
for f, tier in ((LAY1, 1), (LAY2, 2)):
    for r in csv.DictReader(open(f)):
        cx, cy = float(r["center_carla_x"]), -float(r["center_carla_y"]); yaw = -float(r["yaw_deg"])
        placed.setdefault(r["way_id"], []).append((pcl.rect(cx, cy, yaw, float(r["length_m"]), float(r["width_m"])), tier, r["name"]))

# 차도·인도(도로망 v3.26) + 0.5m
LP = [W.loads(p["wkt"]) for p in json.load(open(LANES))["polys"]]
LT = STRtree(LP)
def lanes_near(g, d):
    return unary_union([LP[i] for i in LT.query(g.buffer(d))]) if len(LT.query(g.buffer(d))) else Polygon()

# 건물
rows = []
for w, p, tg in K.osm_ways(lambda tg: "building" in tg):
    if len(p) < 4: continue
    P = Polygon(p).buffer(0)
    if P.is_empty: continue
    inside = P.centroid.within(B)
    if not inside and w not in placed: continue
    nm = tg.get("name", ""); mm = re.search(r"\(\s*([A-Z]\d+[-\d]*)\s*\)", nm); ref = tg.get("ref") or (mm.group(1) if mm else "")
    lv, src = levels_of(tg)
    rows.append(dict(way_id=w, name=nm, number=ref, levels=lv, levels_src=src, height_m=round(lv * FLOOR_M, 1), osm_levels_tag=tg.get("building:levels", ""),
                     building_tag=tg.get("building", ""), inside=inside, placed_v417=w in placed, area_m2=round(P.area, 1), cx=round(P.centroid.x, 2), cy=round(P.centroid.y, 2), P=P))

# B1a 놓인 건물 비교
cmp_rows = []
for r in rows:
    if not r["placed_v417"]: continue
    R = unary_union([x[0] for x in placed[r["way_id"]]]); P = r["P"]
    cmp_rows.append(dict(way_id=r["way_id"], name=r["name"], number=r["number"], tier=placed[r["way_id"]][0][1], parts=len(placed[r["way_id"]]), inside=r["inside"],
                         area_osm=r["area_m2"], area_boxes=round(R.area, 1), center_d_m=round(R.centroid.distance(P.centroid), 2),
                         cover=round(R.intersection(P).area / P.area, 3), spill=round(R.difference(P).area / R.area, 3), iou=round(R.intersection(P).area / R.union(P).area, 3)))

# B1b 직사각형 나누기
def decompose(P, nm_):
    mrr = P.minimum_rotated_rectangle; cs = list(mrr.exterior.coords)
    e = max(((cs[i], cs[i + 1]) for i in range(4)), key=lambda q: math.dist(*q))
    th = math.degrees(math.atan2(e[1][1] - e[0][1], e[1][0] - e[0][0])); org = P.centroid
    Q = rotate(P, -th, origin=org)
    x0, y0, x1, y1 = Q.bounds; nx = max(1, int(math.ceil((x1 - x0) / CELL))); ny = max(1, int(math.ceil((y1 - y0) / CELL)))
    from shapely import contains_xy
    xs = x0 + (np.arange(nx) + 0.5) * CELL; ys = y0 + (np.arange(ny) + 0.5) * CELL; XX, YY = np.meshgrid(xs, ys)
    ins = contains_xy(Q, XX, YY)                       # [ny, nx]
    cov = np.zeros_like(ins); rects = []; ms = int(round(MINSIDE / CELL))
    def iou_now():
        if not rects: return 0.0
        U = unary_union([rr for rr in rects_world(rects)]); return U.intersection(P).area / U.union(P).area
    def rects_world(rs):
        return [rotate(box(x0 + a * CELL, y0 + b * CELL, x0 + (a2 + 1) * CELL, y0 + (b2 + 1) * CELL), th, origin=org) for a, b, a2, b2 in rs]
    cap = nmax(P.area)
    while ins.sum() > 0:
        if len(rects) >= cap:
            if cap == nmax(P.area) and iou_now() < 0.90: cap = 2 * cap   # 90% 못 미치면 한 번만 상한 두 배
            else: break
        unc = (ins & ~cov).astype(np.int64)
        if unc.sum() < ms * ms: break
        S = np.zeros((ny + 1, nx + 1), np.int64); S[1:, 1:] = unc.cumsum(0).cumsum(1)
        def usum(a, b, a2, b2): return S[b2 + 1, a2 + 1] - S[b, a2 + 1] - S[b2 + 1, a] + S[b, a]
        best = None; h = np.zeros(nx, np.int64)
        for j in range(ny):
            h = np.where(ins[j], h + 1, 0); st = []
            for i in range(nx + 1):
                hi = h[i] if i < nx else 0; start = i
                while st and st[-1][1] >= hi:
                    s0, hh = st.pop()
                    if hh >= ms and i - s0 >= ms:
                        a, b, a2, b2 = s0, j - hh + 1, i - 1, j; g = usum(a, b, a2, b2)
                        if best is None or g > best[0]: best = (g, (a, b, a2, b2))
                    start = s0
                if not st or st[-1][1] < hi: st.append((start, hi))
        if best is None or best[0] < ms * ms: break
        a, b, a2, b2 = best[1]; rects.append(best[1]); cov[b:b2 + 1, a:a2 + 1] = True
        if iou_now() >= 0.95: break
    out = []
    for (a, b, a2, b2), g in zip(rects, rects_world(rects)):
        L_, W_ = (a2 - a + 1) * CELL, (b2 - b + 1) * CELL; c = g.centroid
        out.append(dict(cx=c.x, cy=c.y, yaw=th, L=L_, W=W_, poly=g))
    return out, th

rect_rows, acts, sq = [], [], []; chk = []
for r in rows:
    P = r["P"]; Ln = lanes_near(P, 2.0); cut = P.intersection(Ln.buffer(CLEAR)).area if not Ln.is_empty else 0.0
    Pc = P.difference(Ln.buffer(CLEAR)) if not Ln.is_empty else P
    if Pc.geom_type == "MultiPolygon": Pc = max(Pc.geoms, key=lambda g: g.area) if Pc.area > 0 else Pc
    if Pc.is_empty or Pc.area < 4: chk.append(dict(way_id=r["way_id"], name=r["name"], skipped="깎고 남은 바닥 4m2 밑", cut_m2=round(cut, 1))); continue
    rs, th = decompose(Pc, r["name"])
    if not rs: chk.append(dict(way_id=r["way_id"], name=r["name"], skipped="직사각형 못 고름(짧은 변 1.5m 밑)", cut_m2=round(cut, 1))); continue
    # 차로 여유 검사: 넘치면 그 직사각형을 0.5m 씩 줄임
    for q in rs:
        for _ in range(10):
            if Ln.is_empty or q["poly"].intersection(Ln.buffer(CLEAR)).area < 1e-6: break
            q["L"] = max(MINSIDE, q["L"] - CELL); q["W"] = max(MINSIDE, q["W"] - CELL); q["poly"] = pcl.rect(q["cx"], q["cy"], q["yaw"], q["L"], q["W"])
        q["drop"] = not Ln.is_empty and q["poly"].intersection(Ln.buffer(CLEAR)).area >= 1e-6   # 줄여도 걸리면 뺌
    nd = sum(q["drop"] for q in rs); rs = [q for q in rs if not q["drop"]]
    if not rs: chk.append(dict(way_id=r["way_id"], name=r["name"], skipped="직사각형 모두 차로 여유에 걸림", cut_m2=round(cut, 1))); continue
    U = unary_union([q["poly"] for q in rs]); H = r["height_m"]
    lane_hit = U.intersection(Ln.buffer(CLEAR)).area if not Ln.is_empty else 0.0
    chk.append(dict(way_id=r["way_id"], name=r["name"], number=r["number"], n_rects=len(rs), nmax=nmax(Pc.area), area_osm=r["area_m2"], cut_m2=round(cut, 1),
                    area_cut=round(Pc.area, 1), iou_cut=round(U.intersection(Pc).area / U.union(Pc).area, 3), iou_osm=round(U.intersection(P).area / U.union(P).area, 3),
                    cover_osm=round(U.intersection(P).area / P.area, 3), spill=round(U.difference(P).area / U.area, 3), lane_clear_hit_m2=round(lane_hit, 3), dropped_for_lane=nd))
    for k, q in enumerate(rs):
        a, nL, nW, nH = pcl.cube_plan(q["L"], q["W"], H); c, s_ = math.cos(math.radians(q["yaw"])), math.sin(math.radians(q["yaw"]))
        rect_rows.append(dict(way_id=r["way_id"], name=r["name"], number=r["number"], part=k + 1, parts=len(rs), cx=round(q["cx"], 3), cy=round(q["cy"], 3),
                              yaw_deg=round(q["yaw"], 2), length_m=q["L"], width_m=q["W"], height_m=H, height_src=f"OSM building:levels {r['levels']:g} x 4.0m (s97)" if r["levels_src"] == "OSM" else "가정값 3층 x 4.0m (s97, levels 태그 없음)",
                              cube_a=round(a, 3), cubes=nL * nW * nH, inside=r["inside"]))
        a2 = min(q["L"], q["W"]); m2, n2 = math.ceil(q["L"] / a2 - 1e-9), math.ceil(q["W"] / a2 - 1e-9)   # 점 지움 정사각형: 높이와 무관하게 한 변 = min(L, W)(노드가 정사각형마다 돌아 수를 줄임)
        for u in pcl.spread(q["L"], a2, m2):
            for v in pcl.spread(q["W"], a2, n2):
                x_, y_ = q["cx"] + u * c - v * s_, q["cy"] + u * s_ + v * c
                sq.append(dict(layer="bld50", owner=r["name"] or f"way{r['way_id']}", cx=round(x_, 3), cy=round(y_, 3), yaw_deg=round(q["yaw"], 2), side=round(a2, 3)))
        for u in pcl.spread(q["L"], a, nL):
            for v in pcl.spread(q["W"], a, nW):
                x_, y_ = q["cx"] + u * c - v * s_, q["cy"] + u * s_ + v * c
                for zc in pcl.spread(H, a, nH):
                    acts.append(dict(layer="bld50", kind="cube", source=f"OSM way{r['way_id']} {r['name']} part{k + 1}", bp="static.prop.mesh", mesh_path=pcl.CUBE["path"],
                                     scale=round(a / pcl.CUBE["side"], 3), x=round(x_, 3), y=round(y_, 3), z=round(zc + H / 2, 3), yaw_deg=round(q["yaw"], 2)))

# 출력
def wcsv(path, rr):
    rr = [{k: v for k, v in x.items() if k != "P"} for x in rr]
    with open(path, "w", newline="") as f:
        if rr: wr = csv.DictWriter(f, fieldnames=list(rr[0])); wr.writeheader(); wr.writerows(rr)
ins_rows = [r for r in rows if r["inside"]]
census = dict(n_inside=len(ins_rows), n_named=sum(bool(r["name"]) for r in ins_rows), n_numbered=sum(bool(r["number"]) for r in ins_rows),
              n_levels_tag=sum(r["levels_src"] == "OSM" for r in ins_rows), n_placed_v417=sum(r["placed_v417"] for r in ins_rows),
              n_missing=sum(not r["placed_v417"] for r in ins_rows), area_inside_m2=round(sum(r["area_m2"] for r in ins_rows), 1),
              area_missing_m2=round(sum(r["area_m2"] for r in ins_rows if not r["placed_v417"]), 1), n_outside_but_placed=sum(not r["inside"] for r in rows),
              placed_cmp=dict(n=len(cmp_rows), center_d_med=float(np.median([c["center_d_m"] for c in cmp_rows])), center_d_max=max(c["center_d_m"] for c in cmp_rows),
                              cover_med=float(np.median([c["cover"] for c in cmp_rows])), iou_med=float(np.median([c["iou"] for c in cmp_rows])),
                              iou_min=min(c["iou"] for c in cmp_rows), n_iou_ge_090=sum(c["iou"] >= 0.9 for c in cmp_rows)))
wcsv(OUT / "census_s97.csv", rows); wcsv(OUT / "placed_vs_osm_s97.csv", cmp_rows); wcsv(OUT / "rects_v50.csv", rect_rows)
wcsv(OUT / "missing_s97.csv", sorted([r for r in ins_rows if not r["placed_v417"]], key=lambda r: -r["area_m2"]))
(OUT / "census_s97.json").write_text(json.dumps(dict(note="세션97 B1a 전수 조사. 경계 relation 6705106 안(중심). 데이터 (c) OpenStreetMap contributors, ODbL 1.0", src_osm=str(K.OSM_RAW.relative_to(C)),
                                                   src_osm_sha256=sha(K.OSM_RAW), layout=[str(LAY1.relative_to(C)), str(LAY2.relative_to(C))], **census), ensure_ascii=False, indent=1))
ok = [c for c in chk if "n_rects" in c]
summ = dict(n_buildings=len(ok), n_skipped=len(chk) - len(ok), n_rects=len(rect_rows), n_cubes=len(acts), n_squares=len(sq),
            iou_cut_min=min(c["iou_cut"] for c in ok), iou_cut_med=float(np.median([c["iou_cut"] for c in ok])), n_iou_cut_ge_090=sum(c["iou_cut"] >= 0.9 for c in ok),
            iou_osm_med=float(np.median([c["iou_osm"] for c in ok])), n_iou_osm_ge_090=sum(c["iou_osm"] >= 0.9 for c in ok), cut_total_m2=round(sum(c["cut_m2"] for c in chk), 1),
            n_cut=sum(c["cut_m2"] > 0 for c in chk), lane_clear_hit_max=max(c["lane_clear_hit_m2"] for c in ok), height_assumed=sum(1 for r in rows if r["levels_src"] != "OSM"))
(OUT / "layers_v50_check.json").write_text(json.dumps(dict(summary=summ, per_building=chk), ensure_ascii=False, indent=1))
(OUT / "layers_v50.json").write_text(json.dumps(dict(note="세션97 레이어 v5.0 건물 = OSM 바닥 모양 직사각형 나눔 + 정육면체(GroundCube) 겉모양 A. 만든 것 map/scripts/s97_buildings_v50.py. 이전 건물 레이어(v2 + v4.17 배치표)와 바꿔 씀(같이 켜지 않음). 좌표 지도 좌표. 데이터 (c) OpenStreetMap contributors, ODbL 1.0",
                                                 actors=acts), ensure_ascii=False))
(OUT / "building_rects_v50.json").write_text(json.dumps(dict(source="map/data/layers_v50/layers_v50.json", frame="map", note="세션97 건물 점 지움 새 판: 레이어 v5.0 정육면체 바닥 정사각형(s69_building_rects.json 꼴). 여유는 노드 --bpad", rects=sq)))
(OUT / "layers_v50_changes.json").write_text(json.dumps(dict(script="map/scripts/s97_buildings_v50.py", lanes=str(LANES), lanes_sha256=sha(LANES), src_osm_sha256=sha(K.OSM_RAW),
    prev_layout=[dict(path=str(p.relative_to(C)), sha256=sha(p)) for p in (LAY1, LAY2)], rule=dict(floor_m=FLOOR_M, default_levels=DEF_LEVELS, clear_m=CLEAR, cell_m=CELL, min_side_m=MINSIDE, iou_stop=0.95, nmax="<300m2 4, <2000m2 8, 그 밖 12"),
    out={p.name: dict(sha256=sha(p), bytes=p.stat().st_size) for p in sorted(OUT.glob("*")) if p.name != "layers_v50_changes.json"}, summary=summ, census=census), ensure_ascii=False, indent=1))
print(json.dumps(census, ensure_ascii=False)); print(json.dumps(summ, ensure_ascii=False))
