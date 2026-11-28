#!/usr/bin/env python3
"""세션96c: Lanelet2 v3.3zb = v3.3za(4738d430) + 쌍 21 우회전 연결(고침 목록 map/data/s96c_v33zb_spec.json). 도로망 v3.24 위
까닭: 쌍 21 목표(main_gate_inner_se, 1410 -2 = 75627 시작 6.5m)로 가려면 연결 39216 이 1410 -1(75629)로 들어간 뒤 6.5m 안에 오른쪽 차로 바꿈이 필요.
  Autoware lane_change_right 가 WAITING_FOR_EXECUTION 에 머물고 차가 꺾기 전에 섬(세션96b P8 실행 로그)
- 'split': 레인렛(과 같은 경계를 쓰는 옆 레인렛)을 가운데 선 위 한 점의 법선으로 자름. 경계 way 에 자른 점 노드를 넣고 두 way 로 나눔.
  앞 토막은 원래 id, 뒤 토막은 새 id(태그 그대로 + s96c split_back_of_<id>)
- 'conn': 자른 점 둘을 잇는 새 연결 레인렛. 가운데 선 = 직선 L1 + 원호 R + 직선 L2(따로 그린 centerline way). 경계 = 가운데 선 ±폭/2,
  바깥 쪽만 W_OUT 넓힘(시작 ramp_in m, 끝 ramp_out m 에서 0 으로). 양 끝 노드는 자른 점 노드(앞뒤 레인렛과 같이 씀). 태그는 tags_from 레인렛 것 + s96c
- 'extend': 이미 있는 연결 레인렛(lanelet)을 뒤 레인렛(to) 안으로 cut_to m 늘림(뒤 레인렛은 그 자리에서 자르고 짧은 앞 토막은 다른 앞 레인렛용으로 남김).
  가운데 선 = 원래 centerline + 직선. 경계 = 가운데 선 ±폭/2, widen 목록대로 쪽마다 넓힘(from m 부터 ramp_in m 에 걸쳐 켜고, to 가 있으면 거기서 ramp_to m 에 걸쳐 끔, 끝 ramp_out m 에서 0). 시작 노드는 원래 것
- 원래 노드·way 는 지우지 않음(안 쓰게 된 경계 way 만 L2.write 가 뺌)
사용: .venv-carla/bin/python map/scripts/s96c_make_v33zb.py <src.osm> <xodr> <out.osm> <changes.json> <spec.json>"""
import hashlib, json, math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent)); import s88_newroads as NR
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
SRC, XO, OUT, OC, SPF = [Path(a) for a in sys.argv[1:6]]
src = SRC.read_text(); l2 = NR.L2(src); SP = json.loads(SPF.read_text())["specs"]; log = []
def hd(a, b): return math.atan2(b[1] - a[1], b[0] - a[0])
def cl(l):
    mm = l2.RELS[l][0]; return [l2.P(n) for n in l2.WAYS[mm["centerline"]][0]] if "centerline" in mm else l2.center(l)
CUTN = {}   # (way, 자른 점 이름) -> 넣은 노드
def cut_way(w, c, h, name):
    """way w 를 점 c·방향 h 의 법선과 만나는 곳에서 노드를 넣어 둘로. (앞 way, 뒤 way, 노드) — way 자기 순서"""
    key = (w, name)
    nd, tg = l2.WAYS[w]
    if key not in CUTN:
        ln = LineString([(c[0] - 6 * -math.sin(h), c[1] - 6 * math.cos(h)), (c[0] + 6 * -math.sin(h), c[1] + 6 * math.cos(h))])
        best = None
        for i in range(len(nd) - 1):
            seg = LineString([l2.P(nd[i]), l2.P(nd[i + 1])]); x = seg.intersection(ln)
            if not x.is_empty and x.geom_type == "Point": best = (i, (x.x, x.y)); break
        assert best, ("자르는 선이 경계와 안 만남", w, name)
        i, p = best; k = l2.add_node(*p); nd = nd[:i + 1] + [k] + nd[i + 1:]; l2.WAYS[w] = (nd, tg); CUTN[key] = k
    k = CUTN[key]; j = nd.index(k)
    return l2.add_way(nd[:j + 1], tg), l2.add_way(nd[j:], tg), k
NEWW = {}
def split_ll(l, c, h, name):
    """레인렛 l 을 자름. 반환 (앞 id, 뒤 id, 왼 노드, 오른 노드)"""
    mm, tg = l2.RELS[l]; st = cl(l)[0]; out = {}
    for side in ("left", "right"):
        w = mm[side]
        if (w, name) not in NEWW: NEWW[(w, name)] = cut_way(w, c, h, name)
        a, b, k = NEWW[(w, name)]
        na = l2.WAYS[a][0]; d_a = min(math.dist(l2.P(n), st) for n in (na[0], na[-1])); nb = l2.WAYS[b][0]; d_b = min(math.dist(l2.P(n), st) for n in (nb[0], nb[-1]))
        out[side] = (a, b, k) if d_a < d_b else (b, a, k)
    nid = l2.new_id(); base = [x for x in tg if not x[0].startswith("s96c")]
    l2.RELS[l] = ({"left": out["left"][0], "right": out["right"][0]}, list(tg)); l2.changed.add(l)
    l2.RELS[nid] = ({"left": out["left"][1], "right": out["right"][1]}, base + [("s96c", f"split_back_of_{l} {name}")])
    return l, nid, out["left"][2], out["right"][2]
def offset(pts, ds):
    out = []
    for i, p in enumerate(pts):
        a, b = pts[max(0, i - 1)], pts[min(len(pts) - 1, i + 1)]; h = hd(a, b); d = ds[i]; out.append((p[0] - d * math.sin(h), p[1] + d * math.cos(h)))
    return out
def offset_pt(pts, i, d):
    a, b = pts[max(0, i - 1)], pts[min(len(pts) - 1, i + 1)]; h = hd(a, b); p = pts[i]; return (p[0] - d * math.sin(h), p[1] + d * math.cos(h))
_SURF = []
def DRV(c, r):
    """xodr driving 면(geom88 Surf, CARLA 0.9.15 파이썬). extend 에 clip_driving 이 있을 때만 씀"""
    if not _SURF:
        sys.path.insert(0, str(Path.home() / "campus_mobility_sim/integration/logs/s88/build")); import geom88 as G; _SURF.append(G.Surf(XO.read_text()))
    return _SURF[0].surface(c, r)
def at_station(l, s):
    c = LineString(cl(l)); s = s if s >= 0 else c.length + s; p = c.interpolate(s); a = c.interpolate(max(0, s - 0.5)); b = c.interpolate(min(c.length, s + 0.5))
    return (p.x, p.y), hd((a.x, a.y), (b.x, b.y))
def arc_center(P0, h0, P1, h1, R):
    """P0(h0) 직선 L1 -> 원호 R -> 직선 L2 -> P1(h1). 지역 좌표에서 풂"""
    c0, s0 = math.cos(h0), math.sin(h0); dx, dy = P1[0] - P0[0], P1[1] - P0[1]; U, V = dx * c0 + dy * s0, -dx * s0 + dy * c0
    th = (h1 - h0 + math.pi) % (2 * math.pi) - math.pi; a = abs(th); sg = 1 if th > 0 else -1
    ex, ey = R * math.sin(a), sg * R * (1 - math.cos(a)); L2 = (V - ey) / (sg * math.sin(a)); L1 = U - ex - L2 * math.cos(a)
    assert L1 >= 0 and L2 >= 0, ("직선 길이 음수", L1, L2)
    pts = [(u, 0.0) for u in [i * 0.25 for i in range(int(L1 / 0.25) + 1)]]; m = max(8, int(R * a / 0.2)); arc_s = (len(pts) - 1) * 0.25
    pts += [(L1 + R * math.sin(a * k / m), sg * R * (1 - math.cos(a * k / m))) for k in range(1, m + 1)]
    n2 = max(1, int(L2 / 0.25)); sx, sy = pts[-1]
    pts += [(sx + L2 * math.cos(th) * k / n2, sy + L2 * math.sin(th) * k / n2) for k in range(1, n2 + 1)]
    mp = [(P0[0] + u * c0 - v * s0, P0[1] + u * s0 + v * c0) for u, v in pts]; err = math.dist(mp[-1], P1); mp[0], mp[-1] = P0, P1
    return mp, dict(L1=round(L1, 2), L2=round(L2, 2), arc_len=round(R * a, 2), turn_deg=round(math.degrees(th), 1), end_err=round(err, 4)), sg
def extend(sp):
    rec = dict(sp); lid = sp["lanelet"]; mm, tg = l2.RELS[lid]; Lb, Rb = l2.bounds(lid); old = cl(lid)
    c1, h1 = at_station(sp["to"], sp["cut_to"]); t_a, t_b, tL, tR = split_ll(sp["to"], c1, h1, "x_" + lid)
    for nb in sp.get("to_neighbors", []):
        n_a, n_b, _, _ = split_ll(nb, c1, h1, "x_" + lid); rec.setdefault("neighbor_split", []).append([n_a, n_b])
    P1 = ((l2.P(tL)[0] + l2.P(tR)[0]) / 2, (l2.P(tL)[1] + l2.P(tR)[1]) / 2); E_ = old[-1]
    n = max(1, int(math.dist(E_, P1) / 0.25)); pts = list(old) + [(E_[0] + (P1[0] - E_[0]) * k / n, E_[1] + (P1[1] - E_[1]) * k / n) for k in range(1, n + 1)]
    acc = [0.0]
    for a, b in zip(pts, pts[1:]): acc.append(acc[-1] + math.dist(a, b))
    Lt = acc[-1]; hw = math.dist(l2.P(Lb[0]), l2.P(Rb[0])) / 2; W = max(w["W"] for w in sp["widen"]); ro = sp["ramp_out"]
    # widen: [{side, W, from, ramp_in, [to, ramp_to]}] 쪽마다 더함. 끝 ramp_out m 에서 0
    def wprof(side, s):
        v = 0.0
        for w in sp["widen"]:
            if w["side"] != side: continue
            v = max(v, w["W"] * max(0.0, min(1.0, (s - w["from"]) / w["ramp_in"], (w.get("to", 1e9) - s) / w.get("ramp_to", 1.0) + 1.0)))
        return v * max(0.0, min(1.0, (Lt - s) / ro))
    dl = [hw + wprof("left", s) for s in acc]; dr = [-(hw + wprof("right", s)) for s in acc]
    if sp.get("clip_driving") is not None:   # 넓힌 경계 점이 xodr driving 면(안쪽 clip_driving m) 밖이면 폭을 줄임(원래 반폭 밑으로는 안 줄임)
        Din = DRV(pts[len(pts) // 2], 60).buffer(-sp["clip_driving"]); nclip = 0
        for dd in (dl, dr):
            for i in range(len(pts)):
                sg = 1 if dd[i] > 0 else -1
                while abs(dd[i]) > hw + 1e-6 and not Din.contains(Point(offset_pt(pts, i, dd[i]))): dd[i] -= sg * 0.05; nclip += 1
        rec["clip_steps"] = nclip
    nl, nr = offset(pts, dl), offset(pts, dr)
    rec["end_gap_m"] = [round(math.dist(nl[0], l2.P(Lb[0])), 3), round(math.dist(nl[-1], l2.P(tL)), 3), round(math.dist(nr[0], l2.P(Rb[0])), 3), round(math.dist(nr[-1], l2.P(tR)), 3)]
    wl = l2.add_way([Lb[0]] + [l2.add_node(*p) for p in nl[1:-1]] + [tL], l2.WAYS[mm["left"]][1]); wr = l2.add_way([Rb[0]] + [l2.add_node(*p) for p in nr[1:-1]] + [tR], l2.WAYS[mm["right"]][1])
    wc = l2.add_way([l2.add_node(*p) for p in pts], [])
    l2.RELS[lid] = ({"left": wl, "right": wr, "centerline": wc}, list(tg) + [("s96c", f"{sp['name']} extend {sp['cut_to']} W_OUT {W}")]); l2.changed.add(lid)
    poly = Polygon(nl + nr[::-1])
    rec.update(to_front=t_a, to_back=t_b, length_old=round(LineString(old).length, 2), length=round(Lt, 2), poly_valid=poly.is_valid,
               center_inside=all(poly.buffer(0).buffer(0.02).contains(Point(p)) for p in pts), old_left=mm["left"], old_right=mm["right"], new_left=wl, new_right=wr, new_centerline=wc)
    return rec
for sp in SP:
    if sp.get("kind") == "extend": log.append(extend(sp)); continue
    rec = dict(sp)
    # 1) 자르기: 앞 레인렛(from) 끝에서 cut_from m 앞, 뒤 레인렛(to) 시작에서 cut_to m 뒤
    c0, h0 = at_station(sp["from"], -sp["cut_from"]); f_a, f_b, fL, fR = split_ll(sp["from"], c0, h0, "p_from")
    c1, h1 = at_station(sp["to"], sp["cut_to"]); t_a, t_b, tL, tR = split_ll(sp["to"], c1, h1, "p_to")
    for nb in sp.get("to_neighbors", []):   # 뒤 레인렛과 경계를 같이 쓰는 같은 방향 옆 차로도 같은 자리에서 자름(차로 바꿈 이웃 유지)
        n_a, n_b, _, _ = split_ll(nb, c1, h1, "p_to"); rec.setdefault("neighbor_split", []).append([n_a, n_b])
    rec.update(from_front=f_a, from_back=f_b, to_front=t_a, to_back=t_b)
    # 2) 새 연결
    P0 = ((l2.P(fL)[0] + l2.P(fR)[0]) / 2, (l2.P(fL)[1] + l2.P(fR)[1]) / 2); P1 = ((l2.P(tL)[0] + l2.P(tR)[0]) / 2, (l2.P(tL)[1] + l2.P(tR)[1]) / 2)
    pts, info, sg = arc_center(P0, h0, P1, h1, sp["R"]); rec.update(info)
    acc = [0.0]
    for a, b in zip(pts, pts[1:]): acc.append(acc[-1] + math.dist(a, b))
    Lt = acc[-1]; hwL = math.dist(l2.P(fL), l2.P(fR)) / 2; hwR = math.dist(l2.P(tL), l2.P(tR)) / 2
    W, ri, ro = sp["W_OUT"], sp["ramp_in"], sp["ramp_out"]
    wout = [W * max(0.0, min(1.0, s / ri, (Lt - s) / ro)) for s in acc]
    hw = [hwL + (hwR - hwL) * s / Lt for s in acc]
    outer = "left" if sg < 0 else "right"   # 오른쪽 꺾임이면 바깥 = 왼쪽
    nin = [sp.get("N_IN", 0.0) * w / W for w in wout] if W > 0 else [0.0] * len(pts)   # 안쪽 좁힘(같은 켜짐 꼴): 안쪽 모퉁이 인도 끝을 피함
    dl = [hw[i] + (wout[i] if outer == "left" else -nin[i]) for i in range(len(pts))]; dr = [-(hw[i] + (wout[i] if outer == "right" else -nin[i])) for i in range(len(pts))]
    nl, nr = offset(pts, dl), offset(pts, dr)
    rec["end_gap_m"] = [round(math.dist(nl[0], l2.P(fL)), 3), round(math.dist(nl[-1], l2.P(tL)), 3), round(math.dist(nr[0], l2.P(fR)), 3), round(math.dist(nr[-1], l2.P(tR)), 3)]
    wl = l2.add_way([fL] + [l2.add_node(*p) for p in nl[1:-1]] + [tL], l2.WAYS[l2.RELS[sp["tags_from"]][0]["left"]][1])
    wr = l2.add_way([fR] + [l2.add_node(*p) for p in nr[1:-1]] + [tR], l2.WAYS[l2.RELS[sp["tags_from"]][0]["right"]][1])
    wc = l2.add_way([l2.add_node(*p) for p in pts], [])
    tg = [x for x in l2.RELS[sp["tags_from"]][1] if not x[0].startswith(("s88", "s96b"))] + [("s96c", f"{sp['name']} R {sp['R']} W_OUT {W}")]
    k = l2.new_id(); l2.RELS[k] = ({"left": wl, "right": wr, "centerline": wc}, tg)
    rmin = 1e9
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        A, B, C = math.dist(b, c), math.dist(a, c), math.dist(a, b); s_ = abs((b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]))
        if s_ > 1e-9 and min(A, C) > 0.05: rmin = min(rmin, A*B*C/(2*s_))
    poly = Polygon(nl + nr[::-1]).buffer(0)
    rec.update(new_lanelet=k, length=round(Lt, 2), rmin=round(rmin, 2), steer_need=round(math.atan(3.661 / rmin), 3), poly_valid=Polygon(nl + nr[::-1]).is_valid,
               center_inside=all(poly.buffer(0.02).contains(Point(p)) for p in pts), area_m2=round(poly.area, 1), P0=[round(v, 3) for v in P0], P1=[round(v, 3) for v in P1])
    log.append(rec)
t = l2.write(); OUT.parent.mkdir(parents=True, exist_ok=True); OUT.write_text(t); sha = hashlib.sha256(t.encode()).hexdigest()
json.dump(dict(src=str(SRC), src_sha256=hashlib.sha256(src.encode()).hexdigest(), out=str(OUT), out_sha256=sha, out_bytes=len(t.encode()), on_xodr=str(XO),
               on_xodr_sha256=hashlib.sha256(XO.read_bytes()).hexdigest(), spec=str(SPF), spec_sha256=hashlib.sha256(SPF.read_bytes()).hexdigest(),
               changes=log, dropped_ways=l2.log.get("dropped_ways"), script="map/scripts/s96c_make_v33zb.py", session="s96c"), open(OC, "w"), ensure_ascii=False, indent=1)
print(sha[:16], len(t.encode()), [{k: v for k, v in r.items() if k in ("name", "new_lanelet", "from_back", "to_back", "neighbor_split", "length", "L1", "L2", "rmin", "steer_need", "end_gap_m", "poly_valid", "center_inside")} for r in log])
