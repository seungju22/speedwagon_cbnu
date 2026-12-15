"""11/16: 인지 시나리오 평가(서버 없이, 회차 뒤). 시스템 python3 로도 돎(표준 라이브러리만).

입력
- <runs.jsonl>: scn_run.py 시나리오별 시각·상태·놓은 물체(bbox)·충돌
- 틱 CSV(<tag>_<id>_<speed>.csv): 자차·물체 자리·속도·간격, 0.05 s
- 객체 기록 CSV(perception/tools/s90c_obj_log.py, --hz 10 권장): kind=ego/object/cluster/pfactor, stamp = ROS 시각
- 정의 파일(통과 기준)

시각 맞추기: 객체 기록 stamp 와 CARLA sim 시각은 원점이 다름 -> 자차가 움직이는 틱에서 같은 자리(0.3 m 안)의 ego 줄을 찾아 sim - stamp 중앙값

잴 것(정의)
- first_det: 물체가 객체 기록 'object'(최종 객체, map)와 처음 맞은 틱의 앞 범퍼 간격 gap(m, 자차 진행 방향)과 상자 거리 box. 맞음 = 물체 가운데에서 max(1.0, 물체 반지름 + 0.5) m 안, 시각 차 0.15 s 안
- min_dist: 상자 사이 최소 거리(근사, 실행기 box 칸)
- min_ttc: 자차 통로(옆 |lat| <= 자차 반폭 + 물체 반지름 + 0.5) 안·앞(gap > 0)에서 gap / 다가오는 속도
- stopped: 물체를 놓은 뒤 자차 v < 0.05 가 0.5 s 넘게 이어진 일이 있고, 그때 통로 안 앞 25 m 안에 물체가 있음
- H 표시: 정지 0.3 s 앞 틱의 v 가 0.3~2.3 m/s 이고 거기서 0.3 s 안에 0.05 밑(감속 3 m/s2 넘음), 그 사이 brake 0 초과 0.1 이하 -> 'CARLA 스프린터 저속 브레이크 순간 정지'(s90d 4a0).
  감속 최대에서 뺌. H 정지가 3 s 안에 다시 떠나면 stopped 로 안 셈(물리 쪽 순간 정지). 3 s 넘게 서 있으면 섬으로 셈(Autoware 도 세우려던 것)
- max_decel: 0.2 s 창 속도 차로 본 가장 큰 감속(H 표시 창 뺌)
- restart: 정지 뒤 통로가 빈 첫 틱에서 v > 0.5 까지 s. 통로가 안 비면 '정지 유지'
- side_gap: 물체 옆을 지날 때(앞뒤 겹침) 옆 간격 최소
- det_ratio: 상자 거리 range_m 안 틱 중 맞은 틱 비율
- lane_false: 지대 안 노선 가운데 선 1.6 m 안에서 시나리오 물체와 안 맞는 최종 객체 줄 수(지대만 있는 E3·E4·E5)
- stop_reason: 정지 시작 1 s 안 kind=pfactor(label 3 STOP) 모듈 이름
사용: python3 scn_eval.py <runs.jsonl> <objlog.csv> [--defs scenarios_v1.json] [--route data/route_v33s.json] [--out result.json] [--lap-track <i5_track csv>]"""
import argparse, bisect, csv, json, math, os, statistics, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from scn_geom import Route

ap = argparse.ArgumentParser(); ap.add_argument("runs"); ap.add_argument("objlog")
ap.add_argument("--defs", default=os.path.join(HERE, "scenarios_v1.json")); ap.add_argument("--route")
ap.add_argument("--out"); ap.add_argument("--ids", default="")
a = ap.parse_args()
D = json.load(open(a.defs)); DF = D["defaults"]; SC = {s["id"]: s for s in D["scenarios"]}
R = Route(a.route or os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(a.defs)), D["map"]["route_cache"])))

# 객체 기록
EGO, OBJ, PF = [], [], []
for r in csv.DictReader(open(a.objlog)):
    k = r["kind"]
    try: t = float(r["stamp"])
    except ValueError: continue
    if k == "ego": EGO.append((t, float(r["ego_x"]), float(r["ego_y"]), float(r["ego_v"] or 0)))
    elif k == "object": OBJ.append((t, float(r["x"]), float(r["y"]), float(r["dx"] or 0), float(r["dy"] or 0)))
    elif k == "pfactor": PF.append((t, r["i"], r["label"], r["dx"]))
OBJ.sort(); OT = [o[0] for o in OBJ]; PF.sort()

runs = [json.loads(l) for l in open(a.runs) if l.strip()]
ends = {r["id"]: r for r in runs if r.get("ev") == "end"}; spawns = {r["id"]: r for r in runs if r.get("ev") == "spawn"}
skips = {r["id"]: r for r in runs if r.get("ev") == "skip"}


def offset_candidates(rows):
    """자차가 움직이는 틱마다 같은 자리(0.3 m 안) ego 줄들의 sim - stamp 후보(여러 바퀴면 후보가 여럿)"""
    out = []
    for r in rows[::10]:
        if r["ego_v"] < 0.5: continue
        for e in EGO:
            if abs(e[1] - r["ego_x"]) < 0.3 and abs(e[2] - r["ego_y"]) < 0.3 and math.hypot(e[1] - r["ego_x"], e[2] - r["ego_y"]) < 0.3: out.append(r["sim"] - e[0])
    return out


def global_offset(all_rows):
    """회차 전체 후보의 최빈 0.2 s 칸 -> 그 칸 둘레 0.3 s 안 중앙값. sim 과 ROS 시각 차는 한 회차 안에서 일정하다고 봄"""
    c = [x for rows in all_rows for x in offset_candidates(rows)]
    if len(c) < 3: return None
    from collections import Counter
    b = Counter(round(x / 0.2) for x in c).most_common(1)[0][0] * 0.2
    near = [x for x in c if abs(x - b) <= 0.3]
    return statistics.median(near)


def objs_near(t, x, y, rad, tol=0.15):
    i = bisect.bisect_left(OT, t - tol); out = []
    while i < len(OBJ) and OBJ[i][0] <= t + tol:
        if math.hypot(OBJ[i][1] - x, OBJ[i][2] - y) <= rad: out.append(OBJ[i])
        i += 1
    return out


def stop_events(ticks):
    ev = []; i = 0
    while i < len(ticks):
        if ticks[i]["ego_v"] < 0.05:
            j = i
            while j + 1 < len(ticks) and ticks[j + 1]["ego_v"] < 0.05: j += 1
            if ticks[j]["sim"] - ticks[i]["sim"] >= 0.5: ev.append((i, j))
            i = j + 1
        else: i += 1
    return ev


def h_flag(ticks, i):
    """정지 틱 i 앞 0.5 s 안에서 '급격한 낙하'가 시작된 틱 k 를 찾음: v_k 0.3~2.3 m/s, 0.3 s 안에 0.05 밑, 그 사이 brake 0 초과 0.1 이하(s90d 4a0 꼴)"""
    t0 = ticks[i]["sim"]
    for k in range(max(0, i - 12), i):
        if not (0.3 <= ticks[k]["ego_v"] <= 2.3) or t0 - ticks[k]["sim"] > 0.3 + 1e-6: continue
        if (ticks[k]["ego_v"] - ticks[i]["ego_v"]) / max(1e-3, t0 - ticks[k]["sim"]) <= 3.0: continue
        b = [ticks[m]["brake"] for m in range(k, i + 1) if ticks[m]["brake"] > 0]
        if b and max(b) <= 0.1: return True
    return False


def evaluate(sid, end):
    sc = SC.get(sid) or SC.get(sid.split("-")[-1]); spd = str(end.get("speed", 15)); P = dict(DF["pass"]); P.update(sc["pass"])
    res = dict(id=sid, title=sc["title"], speed=int(spd), run_status=end.get("status"), err=end.get("err"))
    if not end.get("csv") or not os.path.exists(end["csv"]):
        res["verdict"] = "안 잼"; return res
    rows = []
    for r in csv.DictReader(open(end["csv"])):
        for k in ("sim", "ego_x", "ego_y", "ego_yaw", "ego_v", "throttle", "brake", "steer", "ox", "oy", "ov", "oyaw", "gap", "lat", "box"): r[k] = float(r[k])
        for k in ("ego_hits", "obj_hits", "trig"): r[k] = int(r[k])
        rows.append(r)
    by_t = {}
    for r in rows: by_t.setdefault(r["sim"], []).append(r)
    ticks = [v[0] for k, v in sorted(by_t.items())]
    off = OFFSET; res["time_offset"] = None if off is None else round(off, 3)
    bbox = {o["name"]: o["bbox"] for o in spawns.get(sid, {}).get("objs", [])}
    occl = {o["name"] for o in spawns.get(sid, {}).get("objs", []) if o.get("role") == "occluder"}
    rows = [r for r in rows if r["obj"] not in occl]          # 가리개(B3 밴)는 잴 것에서 뺌(충돌만 셈)
    by_t = {}
    for r in rows: by_t.setdefault(r["sim"], []).append(r)
    ticks = [v[0] for k, v in sorted(by_t.items())]
    ego_hw = 1.0   # 스프린터 반폭 근사(실행기 bbox 로 바꿀 수 있음)
    det_first = None; det_n = det_in = 0; rng = P.get("det_ratio_range_m")
    min_box = min((r["box"] for r in rows), default=None); min_ttc = None; side = None
    for r in rows:
        bb = bbox.get(r["obj"], [0.6, 0.6, 1.8]); rad = max(bb[0], bb[1]) / 2
        corridor = abs(r["lat"]) <= ego_hw + rad + 0.5
        if corridor and r["gap"] > 0:
            close = r["ego_v"] - r["ov"] * math.cos(r["oyaw"] - r["ego_yaw"])
            if close > 0.1: tt = r["gap"] / close; min_ttc = tt if min_ttc is None else min(min_ttc, tt)
        if -(bb[0] + 6.0) <= r["gap"] <= 0:      # 물체 옆을 지나는 동안(gap = 앞 범퍼에서 물체 상자 뒷면까지)
            sg = abs(r["lat"]) - ego_hw - bb[1] / 2; side = sg if side is None else min(side, sg)
        hit = bool(objs_near(r["sim"] - off, r["ox"], r["oy"], max(1.0, rad + 0.5))) if off is not None else False
        if hit and det_first is None: det_first = dict(gap=round(r["gap"], 2), box=round(r["box"], 2), sim=r["sim"], obj=r["obj"], trig=r["trig"])
        if rng and r["box"] <= rng: det_in += 1; det_n += hit
    res["first_det"] = det_first; res["min_dist"] = None if min_box is None else round(min_box, 2)
    res["min_ttc"] = None if min_ttc is None else round(min_ttc, 2); res["side_gap"] = None if side is None else round(side, 2)
    res["det_ratio"] = None if not det_in else round(det_n / det_in, 3)
    # 정지·H·감속·다시 출발
    stops = []; hwin = []
    for i, j in stop_events(ticks):
        t0 = ticks[i]["sim"]; near = [r for r in by_t[t0] if 0 <= r["gap"] <= 25 and abs(r["lat"]) <= ego_hw + 1.5]
        hf = h_flag(ticks, i)
        if hf: hwin.append((t0 - 0.5, t0 + 0.1))
        why = sorted({p[1] for p in PF if off is not None and abs(p[0] + off - t0) <= 1.0 and p[2] == "3"})
        clear_t = next((ticks[k]["sim"] for k in range(i, len(ticks)) if not [r for r in by_t[ticks[k]["sim"]] if -2 <= r["gap"] <= 25 and abs(r["lat"]) <= ego_hw + 1.0]), None)
        go_t = next((ticks[k]["sim"] for k in range(j, len(ticks)) if ticks[k]["ego_v"] > 0.5), None)
        stops.append(dict(t=round(t0, 2), dur=round(ticks[j]["sim"] - t0, 2), obj_ahead=bool(near), H=hf, why=why,
                          restart=None if clear_t is None or go_t is None else round(go_t - max(clear_t, ticks[j]["sim"]) if go_t >= clear_t else 0.0, 2),
                          hold=clear_t is None))
    res["stops"] = stops; res["stopped"] = any(s["obj_ahead"] and (not s["H"] or s["dur"] >= 3.0) for s in stops)   # H 꼴 순간 정지가 3 s 안에 다시 떠나면 인지 정지로 안 셈
    res["H_stops"] = sum(1 for s in stops if s["H"])
    dec = 0.0
    for k in range(len(ticks)):
        k2 = k
        while k2 + 1 < len(ticks) and ticks[k2 + 1]["sim"] - ticks[k]["sim"] <= 0.2 + 1e-6: k2 += 1
        if k2 == k: continue
        t = ticks[k]["sim"]
        if any(h0 <= t <= h1 for h0, h1 in hwin): continue
        dec = max(dec, (ticks[k]["ego_v"] - ticks[k2]["ego_v"]) / (ticks[k2]["sim"] - t))
    res["max_decel"] = round(dec, 2)
    rs = [s["restart"] for s in stops if s["restart"] is not None and s["obj_ahead"]]; res["restart"] = max(rs) if rs else None
    res["collision"] = len([h for v in (end.get("hits") or {}).values() for h in v if h[1].startswith("vehicle.mercedes.sprinter")]) + len(end.get("ego_hits") or [])
    # 판정
    why = []; rec_only = P.get("record_only")
    sd = DF["stop_dist_m"].get(spd)
    def need(cond, txt):
        if not cond: why.append(txt)
    need(res["collision"] <= P.get("collision_max", 0), "충돌 %d" % res["collision"])
    if P.get("decel_le") is not None: need(res["max_decel"] <= P["decel_le"], "감속 %.1f > %.1f" % (res["max_decel"], P["decel_le"]))
    if "stopped" in P: need(res["stopped"] == P["stopped"], "정지 %s(기대 %s)" % (res["stopped"], P["stopped"]))
    if "min_dist_ge" in P: need(res["min_dist"] is not None and res["min_dist"] >= P["min_dist_ge"], "최소 거리 %s < %s" % (res["min_dist"], P["min_dist_ge"]))
    if "first_det_ge" in P:
        th = sd if P["first_det_ge"] == "stop_dist" else P["first_det_ge"]
        need(det_first is not None and det_first["gap"] >= th, "첫 검출 %s < %s" % (det_first and det_first["gap"], th))
    if "restart_le" in P and res["restart"] is not None: need(res["restart"] <= P["restart_le"], "다시 출발 %.1f s > %s" % (res["restart"], P["restart_le"]))
    if "side_gap_ge" in P and not res["stopped"] and res["side_gap"] is not None: need(res["side_gap"] >= P["side_gap_ge"], "옆 간격 %.2f < %s" % (res["side_gap"], P["side_gap_ge"]))
    if "det_ratio_ge" in P: need(res["det_ratio"] is not None and res["det_ratio"] >= P["det_ratio_ge"], "검출률 %s < %s" % (res["det_ratio"], P["det_ratio_ge"]))
    if off is None: why.append("시각 맞추기 실패(객체 기록 없음?)")
    res["why"] = why
    res["verdict"] = "기록만" if rec_only else ("통과" if not why else "못 넘음")
    if end.get("status") == "hold": res["hold"] = True          # 정지 유지 hold_s 뒤 물체 치움(정상 끝)
    elif end.get("status") not in ("done",): res["verdict"] += "(실행 %s)" % end.get("status")
    return res


def zone_eval(sc):
    """지대만 보는 것: 객체 기록 전체에서 지대 안 노선 1.6 m 안 최종 객체 줄 수(시나리오 물체가 없는 때), 지대 안 STOP 계획 까닭"""
    out = []
    for z in sc.get("zones", []):
        n = 0; times = set()
        for o in OBJ:
            s, lat, d = R.project3(z["seg"], o[1], o[2])
            if z["s0"] <= s <= z["s1"] and d <= 1.6: n += 1; times.add(round(o[0]))
        stopz = 0
        for e in EGO:
            s, lat, d = R.project3(z["seg"], e[1], e[2])
            if z["s0"] <= s <= z["s1"] and d < 3 and e[3] < 0.05: stopz += 1
        out.append(dict(zone=z, lane_obj_rows=n, lane_obj_seconds=len(times), ego_stop_rows=stopz))
    lf = sum(x["lane_obj_rows"] for x in out); fs = sum(1 for x in out if x["ego_stop_rows"] > 0)
    P = sc["pass"]; why = []
    if "lane_false_max" in P and lf > P["lane_false_max"]: why.append("차로 위 객체 %d줄" % lf)
    if "false_stop_max" in P and fs > P["false_stop_max"]: why.append("지대 안 정지 %d곳" % fs)
    return dict(id=sc["id"], title=sc["title"], zones=out, lane_false=lf, false_stop=fs, why=why, verdict="통과" if not why else "못 넘음",
                note="정류장 정차·다른 시나리오 물체가 지대에 있으면 손으로 뺌")


def load_rows(path):
    rows = []
    for r in csv.DictReader(open(path)):
        for k in ("sim", "ego_x", "ego_y", "ego_v"): r[k] = float(r[k])
        rows.append(r)
    return rows


OFFSET = global_offset([load_rows(e["csv"]) for e in ends.values() if e.get("csv") and os.path.exists(e["csv"])])
print("time_offset", None if OFFSET is None else round(OFFSET, 3))
results = []
want = set(a.ids.split(",")) if a.ids else None
for sid, end in ends.items():
    if want and sid not in want: continue
    try: results.append(evaluate(sid, end))
    except Exception as ex: results.append(dict(id=sid, verdict="평가 오류", err="%s: %s" % (type(ex).__name__, ex)))
for sid, sk in skips.items():
    sc = SC.get(sid)
    if sc and sc.get("zones") and not sc.get("objects"): results.append(zone_eval(sc))
    elif not (want and sid not in want): results.append(dict(id=sid, verdict="안 잼", why=[sk.get("msg")]))
for sid, sc in SC.items():
    if sc.get("zones") and sc.get("objects") and sid in ends: results.append(dict(zone_eval(sc), id=sid + "z"))


def line(r):
    fd = r.get("first_det"); s = "%s %s %s" % (r["id"], r.get("speed", ""), r["verdict"])
    if fd: s += " 첫검출 %.1fm" % fd["gap"]
    if r.get("min_dist") is not None: s += " 최소 %.1fm" % r["min_dist"]
    if "stopped" in r: s += " 섬" if r["stopped"] else " 안섬"
    if r.get("H_stops"): s += " H%d" % r["H_stops"]
    if "collision" in r: s += " 충돌%d" % r["collision"]
    if r.get("why"): s += " | " + "; ".join(str(w) for w in r["why"])[:60]
    return s


for r in results: r["line"] = line(r); print(r["line"])
if a.out: json.dump(results, open(a.out, "w"), ensure_ascii=False, indent=1)
