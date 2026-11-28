#!/usr/bin/env python3
"""세션98 1a: 건물 섞어 쓰기 레이어 v5.1(v5.0 그대로 두고 새 판)
사용자 결정(11/25): 노선에서 잘 보이는 랜드마크만 B(외벽 패널), 나머지는 A(v5.0 회색 정육면체). 외벽 재질은 현장 사진 근거가 있는 건물만.
- 사진 근거 표(EVID): OSM 번호(number)로 맞춤. 간판 번호와 OSM 번호·이름이 안 맞으면 근거 없음 -> A
- 재질: 벽돌(붉은·짙은 갈색 모두) = SM_Ap_BodyWin01(벽돌 메시는 이것 하나, B2a 측정), 흰·회색·베이지 판 = SM_Sky_03_BodyWin01(밝은 회색 창 외벽)
- 순서: 랜드마크 5곳(정문 문주 + N2, N13, E2, 도서관 N12, 양성재) 먼저. 이 중 근거 없는 것(N12·양성재)은 A 그대로라 순번 없음.
  그다음 근거 있는 건물을 '노선에서 보이는 정도' 점수 순: score = sqrt(바닥 넓이) x 높이 / max(노선까지 거리, 10m)^2 (보이는 각 넓이 어림)
  노선 = s97L2_cl 순환 자차 자취(integration/logs/s97/cw_s97L2_cl.csv ego_x·ego_y)
- 층 이름: bld51_base(후보 아닌 건물 A), rNN_A(후보 NN 의 A), rNN_B(후보 NN 의 B 패널·지붕), gate_B(정문 문주 둘 + 낮은 돌담). 개수 N 판 = base + r01..rNN B + 나머지 rNN A
- 패널: s97_landmarks.py panels() 와 같은 법(층마다 4.0m 패널, 바깥 면 = 메시 -y). --pscale 2 면 패널 8m(두 층 한 장, actor 1/4)
출력 map/data/layers_v51/layers_v51.json, rank_v51.csv, evidence_v51.csv, layers_v51_check.json. 지도 좌표. 데이터 (c) OpenStreetMap contributors, ODbL 1.0
사용: python3 map/scripts/s98_bld_mix_v51.py [--pscale 1]"""
import argparse, csv, json, math, sys, hashlib
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import s72_common as K
import place_campus_layers as pcl
from shapely import wkt as W
from shapely.geometry import Polygon, LineString, Point
from shapely.ops import unary_union
from shapely.strtree import STRtree
ap = argparse.ArgumentParser(); ap.add_argument("--pscale", type=float, default=1.0); ap.add_argument("--out", default=str(K.BASE / "data/layers_v51"))
a = ap.parse_args(); OUT = Path(a.out); OUT.mkdir(parents=True, exist_ok=True)
C = K.BASE.parent; D50 = K.BASE / "data/layers_v50"
PR = json.load(open(C / "integration/logs/s97/carla/bld_probe.json"))["cand"]
PATH = {"SM_Ap_BodyWin01": "/Game/Carla/Static/Buildings/Apartment01/SM_Ap_BodyWin01.SM_Ap_BodyWin01"}
import re
for p_ in re.findall(r'/Game/[^\s"]+', (C / "integration/logs/s97/carla/c_probe_bld.py").read_text()): PATH[p_.split(".")[-1]] = p_
def M(n):
    d = PR[n]; return dict(name=n, path=PATH[n], l=d["size_m"][0], w=d["size_m"][1], h=d["size_m"][2], cx=d["center"][0], cy=-d["center"][1], cz=d["center"][2])
BRICK, LIGHT, GATE = M("SM_Ap_BodyWin01"), M("SM_Sky_03_BodyWin01"), M("SM_Skyscraper_04_Base_01")
MAT = {"brick": BRICK, "light": LIGHT}
# 사진 근거(docs/field_photos/campus_v2, 파일 cbnu_1124_NN.jpg). 사용자 11/24 목록 + 세션98 사진 대조(integration/logs/s98/a/photo_table.csv)
EVID = {  # OSM number: (사진, 보이는 외벽, 재질, 메모)
    "N2": ("07,10,11,14,15,17,19,29", "흰 판, 휘어진 꼴", "light", ""),
    "N13": ("13", "붉은 벽돌, 둥근 탑", "brick", ""),
    "N15": ("08,16,18", "어두운 갈색 벽돌 + 베이지 세로 띠", "brick", "짙은 갈색 벽돌 메시 없음 -> 벽돌 하나"),
    "N11": ("31,32", "주황빛 붉은 벽돌", "brick", ""),
    "N16-2": ("09", "짙은 회색 판", "light", "짙은 회색 판 메시 없음 -> 가장 가까운 밝은 판"),
    "E8-6": ("49,55", "짙은 갈색 벽돌", "brick", "간판 '공과대학3호관', OSM 이름 토목공학관(번호 맞음)"),
    "E8-8": ("69", "짙은 갈색 벽돌", "brick", "간판 '공과대학4호관', OSM 이름 공학지원센터(번호 맞음)"),
    "E8-4": ("46,51", "주황빛 붉은 벽돌 + 빨간 세로 띠", "brick", ""),
    "E8-5": ("46", "붉은 벽돌(낮음)", "brick", ""),
    "E10": ("76", "주황빛 붉은 벽돌", "brick", "간판 멀리"),
    "E7-3": ("61,62", "짙은 적갈색 벽돌", "brick", ""),
    "E7-1": ("사용자 목록(번호 못 찾음)", "갈색 벽돌 + 베이지 판 + 유리", "brick", "세션98 사진 대조에서 간판 사진 번호 못 찾음, 사용자 11/24 목록 근거"),
    "E3-1": ("57", "흰·회색 판 + 유리", "light", ""),
    "E2": ("사용자 목록(번호 못 찾음)", "흰 기둥", "light", "사용자 11/24 목록 근거"),
    "S9": ("40", "흰 돌 + 파란 유리 탑", "light", ""),
    "S10": ("21,22,24,26,28", "회색 돌판", "light", "사용자 목록 'S10 추정'"),
}
EVID_NAME = {"글로컬교육스포츠센터": ("45,57,59", "주황빛 붉은 벽돌 + 큰 회색 판 상자", "light", "간판 'CBNU 스포츠센터'. OSM 번호 없음, 이름 '스포츠센터' 맞음. 길에서 회색 판 상자가 큼 -> 밝은 판")}
NO_OSM = [("양진재", "60", "OSM 경계 안 건물 목록에 이름 없음"), ("충북대학교병원", "71", "OSM 경계 안 건물 목록에 없음(H3 임상연구동만)"),
          ("E8-11 등 고층 기숙사", "48,64", "OSM 기숙사(예지관·인의관 등) 번호 없음, 간판 번호 안 읽힘"), ("제2학생회관", "-", "OSM 이름 맞는 것 없음(S14 구학생회관·E3 신학생회관은 다른 이름)"),
          ("둥근 탑 짙은 갈색 벽돌 건물(S9 근처)", "34,36", "이름 모름(사용자)")]
LANDMARK = {"main_gate": ["692587909"], "library": ["442066135", "648686778"], "gaesin": ["452267232"], "n13": ["446440341"],
            "yangseong": ["442760311", "442760312", "442760314", "442760315", "442760316", "442760317"]}
CEN = list(csv.DictReader(open(D50 / "census_s97.csv"))); R = list(csv.DictReader(open(D50 / "rects_v50.csv")))
A50 = json.load(open(D50 / "layers_v50.json"))["actors"]
LJ = json.load(open(C / "integration/logs/s97/b1/lanes_v326.json"))["polys"]; LP = [W.loads(p["wkt"]) for p in LJ]; LTYPE = [p["type"] for p in LJ]; LT = STRtree(LP)
# 노선
pts = []
for r in csv.DictReader(open(C / "integration/logs/s97/cw_s97L2_cl.csv")):
    try: p = (float(r["ego_x"]), float(r["ego_y"]))
    except Exception: continue
    if not pts or math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) > 2.0: pts.append(p)
from shapely.geometry import MultiLineString   # 자취가 끊긴 자리(구간 사이 순간 이동, 10m 넘는 뜀)는 잇지 않음
segs, cur = [], [pts[0]]
for p in pts[1:]:
    if math.hypot(p[0] - cur[-1][0], p[1] - cur[-1][1]) > 10.0:
        if len(cur) > 1: segs.append(cur)
        cur = [p]
    else: cur.append(p)
if len(cur) > 1: segs.append(cur)
ROUTE = MultiLineString(segs)

def poly(w): return Polygon([K.osm_xy(i) for i in K.WAYS[w][0]]).buffer(0)
def evid(r):
    if r["number"] in EVID: return EVID[r["number"]]
    for k, v in EVID_NAME.items():
        if r["name"].strip() == k: return v
    return None
rows = []
for r in CEN:
    w = r["way_id"]
    if w not in K.WAYS: continue
    P = poly(w); d = P.distance(ROUTE); area = float(r["area_m2"]); H = float(r["height_m"])
    score = math.sqrt(area) * H / max(d, 10.0) ** 2
    lm = next((k for k, v in LANDMARK.items() if w in v), "")
    e = evid(r)
    rows.append(dict(way_id=w, name=r["name"], number=r["number"], landmark=lm, dist_route_m=round(d, 1), area_m2=area, height_m=H,
                     score=round(score, 4), evidence=("현장 사진 " + e[0]) if e else "근거 없음 -> A", wall=e[1] if e else "", material=e[2] if e else "A", note=e[3] if e else ""))
# 순번: 랜드마크(근거 있음) 먼저, 그다음 근거 있는 것 점수 순
lm_rows = sorted([x for x in rows if x["landmark"] and x["material"] != "A"], key=lambda x: -x["score"])
ot_rows = sorted([x for x in rows if not x["landmark"] and x["material"] != "A"], key=lambda x: -x["score"])
cand = lm_rows + ot_rows
for i, x in enumerate(cand, 1): x["rank"] = i
for x in rows: x.setdefault("rank", 0)

def panels(cx, cy, yaw, L, Wd, H, m, layer, src, pscale):
    """s97_landmarks.py panels() 사본 + 패널 배율 pscale(1 = 층고 4.0m 한 장)"""
    s = 4.0 * pscale / m["h"]; pw, pt, ph = s * m["l"], s * m["w"], s * m["h"]; nz = max(1, math.ceil(H / ph - 1e-9)); out = []
    c0, s0 = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)); boxes = []
    for (u0, v0, dx, dy, D) in [(0, Wd / 2, 1, 0, L), (0, -Wd / 2, 1, 0, L), (L / 2, 0, 0, 1, Wd), (-L / 2, 0, 0, 1, Wd)]:
        nu, nv = (0, 1 if v0 > 0 else -1) if dx else (1 if u0 > 0 else -1, 0)
        n_ = max(1, math.ceil(D / pw - 1e-9))
        for t in pcl.spread(D, pw, n_):
            u, v = u0 + dx * t - nu * pt / 2, v0 + dy * t - nv * pt / 2
            px, py = cx + u * c0 - v * s0, cy + u * s0 + v * c0
            nx, ny = nu * c0 - nv * s0, nu * s0 + nv * c0
            pyaw = math.degrees(math.atan2(-ny, -nx)) - 90.0
            cp, sp_ = math.cos(math.radians(pyaw)), math.sin(math.radians(pyaw)); ox, oy = m["cx"] * s, m["cy"] * s
            boxes.append(pcl.rect(px, py, pyaw, pw, pt))
            for k in range(nz):
                zc = min(H - ph / 2, ph / 2 + k * ph)
                out.append(dict(layer=layer, kind="panel", source=src, bp="static.prop.mesh", mesh_path=m["path"], scale=round(s, 4),
                                x=round(px - (ox * cp - oy * sp_), 3), y=round(py - (ox * sp_ + oy * cp), 3), z=round(zc - m["cz"] * s, 3), yaw_deg=round(pyaw, 2)))
    a2 = min(L, Wd); mr = math.ceil(L / a2 - 1e-9); nr = math.ceil(Wd / a2 - 1e-9)
    for u in pcl.spread(L, a2, mr):
        for v in pcl.spread(Wd, a2, nr):
            out.append(dict(layer=layer, kind="roof", source=src + " 지붕", bp="static.prop.mesh", mesh_path="/Engine/BasicShapes/Plane.Plane", scale=round(a2, 3),
                            x=round(cx + u * c0 - v * s0, 3), y=round(cy + u * s0 + v * c0, 3), z=round(H - 0.02, 3), yaw_deg=round(yaw, 2)))
    return out, boxes

def blocks(cx, cy, yaw, L, Wd, H, m, layer, src):
    """s97_landmarks.py blocks() 사본(정문 문주·돌담)"""
    s = min(L / m["l"], Wd / m["w"], H / m["h"]); bl, bw, bh = s * m["l"], s * m["w"], s * m["h"]
    nL, nW, nH = (math.ceil(D / b - 1e-9) for D, b in ((L, bl), (Wd, bw), (H, bh)))
    c, si = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)); out = []
    for u in pcl.spread(L, bl, nL):
        for v in pcl.spread(Wd, bw, nW):
            for zc in pcl.spread(H, bh, nH):
                ox, oy = m["cx"] * s, m["cy"] * s; bx, by = cx + u * c - v * si, cy + u * si + v * c
                out.append(dict(layer=layer, kind="block", source=src, bp="static.prop.mesh", mesh_path=m["path"], scale=round(s, 4),
                                x=round(bx - (ox * c - oy * si), 3), y=round(by - (ox * si + oy * c), 3), z=round(zc + H / 2 - m["cz"] * s, 3), yaw_deg=round(yaw, 2)))
    return out

acts = []; boxes_all = []
def lane_bad(q, d=0.5): return any(q.distance(LP[i]) < d - 1e-6 for i in LT.query(q.buffer(d)))
dropped = []
for x in list(cand):   # 패널 상자가 차도·인도 0.5m 안에 들면 그 건물은 A 그대로(보수적으로, 일부 패널만 빼면 겉모양이 깨짐)
    m = MAT[x["material"]]; bad = 0
    for r in [r for r in R if r["way_id"] == x["way_id"]]:
        _, bx = panels(float(r["cx"]), float(r["cy"]), float(r["yaw_deg"]), float(r["length_m"]), float(r["width_m"]), float(r["height_m"]), m, "t", "t", a.pscale)
        bad += sum(1 for q in bx if lane_bad(q))
    if bad:
        cand.remove(x); dropped.append(dict(number=x["number"], name=x["name"], bad_panels=bad)); x["material_photo"] = x["material"]; x["material"] = "A"; x["note"] += f" 패널 {bad}장이 차도·인도 0.5m 안 -> A"
for i, x in enumerate(cand, 1): x["rank"] = i
for x in rows:
    if x not in cand: x["rank"] = 0
rank_of = {x["way_id"]: x for x in cand}
acts = [dict(q, layer=("r%02d_A" % rank_of[w]["rank"]) if (w := (re.search(r"way(\d+) ", q["source"]) or [None, None])[1]) in rank_of else "bld51_base") for q in A50]
for x in cand:
    m = MAT[x["material"]]
    for r in [r for r in R if r["way_id"] == x["way_id"]]:
        b, bx = panels(float(r["cx"]), float(r["cy"]), float(r["yaw_deg"]), float(r["length_m"]), float(r["width_m"]), float(r["height_m"]), m,
                       "r%02d_B" % x["rank"], f"OSM way{x['way_id']} part{r['part']} {m['name']} ({x['evidence']})", a.pscale)
        acts += b; boxes_all += [(x["rank"], q) for q in bx]
    x["n_B"] = sum(1 for q in acts if q["layer"] == "r%02d_B" % x["rank"]); x["n_A"] = sum(1 for q in acts if q["layer"] == "r%02d_A" % x["rank"])
# 정문: 베이지 돌기둥 둘(문장) + 낮은 돌담(사용자 결정). 자리 = 레이어 v4.14 deco_gate 기둥 둘. 사진 25(정문 문주) 참고
G0, G1 = (243.9, 973.6), (253.3, 985.5); ux, uy = G1[0] - G0[0], G1[1] - G0[1]; n_ = math.hypot(ux, uy); ux, uy = ux / n_, uy / n_
wyaw = math.degrees(math.atan2(uy, ux)); gate = []
for nm, (gx, gy), L, Wd, H in [("left_pillar", G0, 1.4, 1.4, 11.0), ("right_pillar", G1, 1.4, 1.4, 8.0),   # 바닥 1.4m = v4.14 deco_gate 기둥 바닥과 같음(2.0m 는 인도 0.42m)
                                ("wall_left", (G0[0] - 6.0 * ux, G0[1] - 6.0 * uy), 8.0, 0.8, 1.5), ("wall_right", (G1[0] + 6.0 * ux, G1[1] + 6.0 * uy), 8.0, 0.8, 1.5)]:
    if nm.startswith("wall"):   # 돌담이 차도·인도 0.5m 안이면 바깥으로 0.5m 씩 옮김(최대 10m)
        sg = -1 if nm == "wall_left" else 1
        for _ in range(20):
            if not lane_bad(pcl.rect(gx, gy, wyaw, L, Wd)): break
            gx, gy = gx + sg * 0.5 * ux, gy + sg * 0.5 * uy
    if lane_bad(pcl.rect(gx, gy, wyaw, L, Wd)): gate.append(dict(part=nm, dropped="차도·인도 0.5m 안")); continue
    acts += blocks(gx, gy, wyaw, L, Wd, H, GATE, "gate_B", f"정문 {nm} 사진 25 어림 SM_Skyscraper_04_Base_01")
    boxes_all.append((0, pcl.rect(gx, gy, wyaw, L, Wd))); gate.append(dict(part=nm, x=round(gx, 2), y=round(gy, 2), L=L, W=Wd, H=H))
# 검사: 패널 상자 대 차도·인도 0.5m, 차로(driving) 0.3m
viol05, viol03 = [], []
for rk, q in boxes_all:
    for i in LT.query(q.buffer(0.5)):
        g = LP[i]
        if q.distance(g) < 0.5 - 1e-6: viol05.append((rk, round(q.distance(g), 3)))
    for i in LT.query(q.buffer(0.3)):
        g = LP[i]
        if q.distance(g) < 0.3 - 1e-6 and LTYPE[i] == "driving": viol03.append((rk, round(q.distance(g), 3)))
src = dict(layers_v50=hashlib.sha256((D50 / "layers_v50.json").read_bytes()).hexdigest()[:16], rects=hashlib.sha256((D50 / "rects_v50.csv").read_bytes()).hexdigest()[:16])
(OUT / "layers_v51.json").write_text(json.dumps(dict(note="세션98 레이어 v5.1 건물 섞어 쓰기(v5.0 A + 사진 근거 있는 건물 B 외벽 패널). 층 bld51_base / rNN_A / rNN_B / gate_B. 만든 것 map/scripts/s98_bld_mix_v51.py. 지도 좌표. 데이터 (c) OpenStreetMap contributors, ODbL 1.0",
                                                 pscale=a.pscale, src=src, actors=acts), ensure_ascii=False))
with open(OUT / "rank_v51.csv", "w", newline="") as f:
    k = ["rank", "way_id", "number", "name", "landmark", "dist_route_m", "area_m2", "height_m", "score", "material", "evidence", "wall", "note", "n_A", "n_B"]
    wr = csv.DictWriter(f, k, extrasaction="ignore"); wr.writeheader(); [wr.writerow(x) for x in sorted(rows, key=lambda x: (x["rank"] == 0, x["rank"], -x["score"]))]
with open(OUT / "evidence_v51.csv", "w", newline="") as f:
    wr = csv.writer(f); wr.writerow(["건물", "OSM way", "사진", "보이는 외벽", "쓴 재질", "근거", "메모"])
    for x in sorted(rows, key=lambda x: -x["score"]):
        if x["material"] != "A" or x["landmark"]: wr.writerow([f"{x['number']} {x['name']}", x["way_id"], x["evidence"], x["wall"], {"brick": "SM_Ap_BodyWin01", "light": "SM_Sky_03_BodyWin01", "A": "A(회색 정육면체)"}[x["material"]], x["evidence"], x["note"]])
    for nm, ph, why in NO_OSM: wr.writerow([nm, "-", "현장 사진 " + ph, "", "A", "근거 없음 -> A", why])
chk = dict(pscale=a.pscale, n_actors=len(acts), by_layer={}, cand=[dict(rank=x["rank"], number=x["number"], name=x["name"], material=x["material"], n_A=x["n_A"], n_B=x["n_B"], dist=x["dist_route_m"], score=x["score"]) for x in cand],
           gate=gate, dropped_B=dropped, viol_lane05=len(viol05), viol_drive03=len(viol03), viol_samples=(viol05[:10], viol03[:10]), route_pts=len(pts), route_segs=len(segs), route_len_m=round(ROUTE.length, 1), src=src)
for q in acts: chk["by_layer"][q["layer"]] = chk["by_layer"].get(q["layer"], 0) + 1
(OUT / "layers_v51_check.json").write_text(json.dumps(chk, ensure_ascii=False, indent=1))
print(json.dumps(dict(segs=len(segs), vs=chk["viol_samples"], n=len(acts), base=chk["by_layer"]["bld51_base"], gate=chk["by_layer"].get("gate_B"), v05=len(viol05), v03=len(viol03), route=chk["route_len_m"]), ensure_ascii=False))
for x in cand: print(x["rank"], x["number"], x["material"], x["dist_route_m"], x["score"], x["n_A"], x["n_B"])
