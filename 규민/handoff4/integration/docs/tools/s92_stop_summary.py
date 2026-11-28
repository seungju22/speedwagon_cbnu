"""세션92: s90d_stop_summary.py 사본. 객체 기록·출력 폴더를 integration/logs/$OUTD(기본 s93)로(s92_run_loop_scn.sh 용). (s90d 원문) 세션90d: s89_stop_summary.py 사본(객체 기록·출력 폴더만 s90d). 세션89: s90c_stop_summary.py 사본(객체 기록·출력 폴더만 s89). (s90c 원문) 세션90c: s90b_stop_summary.py 사본(객체 기록·출력 폴더만 s90c). 세션90b 2b: 짧은 주행·순환 주행에서 멈춘 자리마다 앞에 무엇이 있었는지 자동 요약(서버 없음, 회차 끝에 s90b_run_loop.sh 가 부름)
- 멈춤: 브리지 기록(i5_track_<tag>.csv)에서 한 번 움직인 뒤 속도 0.2m/s 밑이 시뮬 3초 넘게 이어진 곳. 구간 목표(--segs 회차 목록) 5m 안 멈춤은 '도착'으로 뺌
- 앞 물체: 객체 기록(logs/s90b/objlog_<tag>.csv, s90b_obj_log.py)에서 자차(뒷축)가 멈춘 자리 1m 안이던 줄만. 뒷축 기준 앞 0~30m(차 앞 4.68m 포함), 옆 3m 안
  (첫 판은 궤적(차 가운데)과 ego(뒷축)가 1.73m 어긋나 줄을 못 찾았음 -> 궤적을 뒷축으로 옮김)
  클러스터(점 수·크기)와 최종 객체(라벨·크기)를 0.7m 격자로 묶어 몇 번 보였는지, 가장 가까운 레이어 물체(종류·거리), 시설 다각형 안(0.3m 넓힘)인지
사용: python s90b_stop_summary.py <tag> [--segs <회차 목록>] [--layers map/data/layers_v46/layers_v46.json] [--polys perception/config/s90b_facility_polygons_v46.json]
출력: integration/logs/s90d/stops_<tag>.json, 화면 첫 줄 요약"""
import argparse, csv, json, math, os
OUTD = os.environ.get("OUTD", "s93")
from shapely import wkt
from shapely.geometry import Point, Polygon
from shapely.strtree import STRtree
C = os.path.expanduser("~/campus_mobility_sim/")
ap = argparse.ArgumentParser(); ap.add_argument("tag"); ap.add_argument("--segs", default="")
ap.add_argument("--layers", default=C + "map/data/layers_v46/layers_v46.json"); ap.add_argument("--polys", default=C + "perception/config/s90b_facility_polygons_v46.json")
a = ap.parse_args()
LAB = {0: "UNKNOWN", 1: "CAR", 2: "TRUCK", 3: "BUS", 4: "TRAILER", 5: "MOTORCYCLE", 6: "BICYCLE", 7: "PEDESTRIAN"}
goals = []
if a.segs:
    for l in open(a.segs):
        if l.startswith("#") or not l.strip(): continue
        f = l.split(); goals.append((float(f[1]), float(f[2])))
rows = list(csv.DictReader(open(C + f"integration/logs/i5_track_{a.tag}.csv")))
RA = 1.729   # 브리지 궤적은 차 원점(가운데), 객체 기록 ego 는 base_link(뒷축). 뒷축 = 원점 - 1.729m(wheels_local 뒤 x, 스프린터)
tr = []
for r in rows:
    if abs(float(r["x"])) <= 1: continue
    h = -math.radians(float(r["yaw"])); x, y = float(r["x"]) - RA * math.cos(h), -float(r["y"]) - RA * math.sin(h)
    tr.append((float(r["sim"]), x, y, h, float(r["v"])))
stops = []; moved = False; cur = None
for t, x, y, h, v in tr:
    if v > 1.0: moved = True
    if not moved: continue
    if v < 0.2:
        if cur is None: cur = [t, t, x, y, h]
        else: cur[1] = t
    else:
        if cur and cur[1] - cur[0] >= 3.0: stops.append(cur)
        cur = None
if cur and cur[1] - cur[0] >= 3.0: stops.append(cur + ["끝까지"])
A = [x for x in json.load(open(a.layers))["actors"] if x["layer"] not in ("ground_grass", "ground_pave", "labels")]
AG = [wkt.loads(x["foot_wkt"]) for x in A]; AT = STRtree(AG)
P = json.load(open(a.polys))["polygons"]
def grow(v, d):
    cx = sum(p[0] for p in v) / len(v); cy = sum(p[1] for p in v) / len(v)
    return Polygon([(cx + (x - cx) * (1 + d / math.hypot(x - cx, y - cy)), cy + (y - cy) * (1 + d / math.hypot(x - cx, y - cy))) for x, y in v])
PG = [grow(v, 0.3) for v in P.values()]; PN = list(P); PT = STRtree(PG)
OL = list(csv.DictReader(open(C + f"integration/logs/{OUTD}/objlog_{a.tag}.csv")))
out = []
for st in stops:
    t0, t1, sx, sy, sh = st[:5]
    near_goal = min((math.dist((sx, sy), g) for g in goals), default=99)
    if near_goal < 5.0 and len(st) == 5: continue
    c, s = math.cos(sh), math.sin(sh); groups = {}
    for r in OL:
        if r["kind"] not in ("cluster", "object") or not r["ego_x"]: continue
        if math.dist((float(r["ego_x"]), float(r["ego_y"])), (sx, sy)) > 1.0: continue
        x, y = float(r["x"]), float(r["y"]); fx = (x - sx) * c + (y - sy) * s; fy = -(x - sx) * s + (y - sy) * c
        if not (0 < fx < 30 and abs(fy) < 3): continue
        k = (r["kind"], round(x / 0.7), round(y / 0.7)); g = groups.setdefault(k, dict(kind=r["kind"], n=0, xs=[], ys=[], fx=[], fy=[], size=[], pts=[], lab=[]))
        g["n"] += 1; g["xs"].append(x); g["ys"].append(y); g["fx"].append(fx); g["fy"].append(fy)
        g["size"].append((float(r["dx"]), float(r["dy"]), float(r["dz"])))
        if r["n_pts"]: g["pts"].append(int(r["n_pts"]))
        if r["label"]: g["lab"].append(LAB.get(int(r["label"]), r["label"]))
    items = []
    for g in groups.values():
        mx, my = sum(g["xs"]) / g["n"], sum(g["ys"]) / g["n"]; q = Point(mx, my)
        ia = min(AT.query(q.buffer(6)), key=lambda i: AG[i].distance(q), default=None)
        inpoly = [PN[i] for i in PT.query(q) if PG[i].contains(q)]
        items.append(dict(kind=g["kind"], seen=g["n"], x=round(mx, 2), y=round(my, 2), ahead_m=round(sum(g["fx"]) / g["n"], 2), left_m=round(sum(g["fy"]) / g["n"], 2),
                          size=[round(max(v[i] for v in g["size"]), 2) for i in range(3)], pts_max=max(g["pts"]) if g["pts"] else None, label=max(set(g["lab"]), key=g["lab"].count) if g["lab"] else None,
                          near_layer=(A[ia]["layer"], A[ia]["kind"], round(AG[ia].distance(q), 2)) if ia is not None else None, in_facility=inpoly[:3]))
    items.sort(key=lambda d: (d["kind"] != "object", d["ahead_m"]))
    vf = {}
    for r in OL:   # 계획 속도 원인(s90b_obj_log.py 2판부터)
        if r["kind"] != "vfactor" or not r["ego_x"] or math.dist((float(r["ego_x"]), float(r["ego_y"])), (sx, sy)) > 1.0: continue
        k = (r["label"], r["n_pts"], r["i"]); g = vf.setdefault(k, dict(behavior=r["label"], status=r["n_pts"], detail=r["i"], n=0, x=float(r["x"]), y=float(r["y"]), dist=float(r["dx"] or 0)))
        g["n"] += 1
    out.append(dict(t=[round(t0, 1), round(t1, 1)], dur_s=round(t1 - t0, 1), x=round(sx, 2), y=round(sy, 2), yaw_deg=round(math.degrees(sh), 1), to_goal_m=round(near_goal, 1),
                    objlog_rows_here=sum(1 for r in OL if r["ego_x"] and math.dist((float(r["ego_x"]), float(r["ego_y"])), (sx, sy)) <= 1.0), velocity_factors=list(vf.values()), ahead=items[:12]))
json.dump(dict(tag=a.tag, stops=out), open(C + f"integration/logs/{OUTD}/stops_{a.tag}.json", "w"), ensure_ascii=False, indent=1)
def one(o):
    f = [d for d in o["ahead"] if d["kind"] == "object"][:1] or o["ahead"][:1]
    v = " 계획 " + ",".join(sorted({g["behavior"] for g in o.get("velocity_factors", [])})) if o.get("velocity_factors") else ""
    if not f: return f"({o['x']},{o['y']}) {o['dur_s']}s 앞 물체 없음{v}"
    d = f[0]; return f"({o['x']},{o['y']}) {o['dur_s']}s 앞 {d['ahead_m']}m {d['kind']} {d['label'] or ''} 점{d['pts_max']} 레이어 {d['near_layer']}{v}"
print(f"stops {len(out)}; " + " | ".join(one(o) for o in out))
for o in out: print(json.dumps(o, ensure_ascii=False)[:600])
