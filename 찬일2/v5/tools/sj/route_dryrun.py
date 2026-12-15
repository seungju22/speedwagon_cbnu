#!/usr/bin/env python3
# offline shortest-route dry run on the Autoware lanelet2 map (no Autoware needed)
# usage: python3 route_dryrun.py lanelet2_map.osm route.json [ban_lanelet_ids,comma]
import heapq, json, math, sys
import xml.etree.ElementTree as ET

osm, routef = sys.argv[1], sys.argv[2]
ban = set(int(x) for x in sys.argv[3].split(",")) if len(sys.argv) > 3 and sys.argv[3] else set()
root = ET.parse(osm).getroot()
P, W, WT = {}, {}, {}
for n in root.iter("node"):
    t = {k.get("k"): k.get("v") for k in n.iter("tag")}
    P[int(n.get("id"))] = (float(t["local_x"]), float(t["local_y"]))
for w in root.iter("way"):
    W[int(w.get("id"))] = [int(nd.get("ref")) for nd in w.iter("nd")]
    WT[int(w.get("id"))] = {k.get("k"): k.get("v") for k in w.iter("tag")}
L = {}
for r in root.iter("relation"):
    t = {k.get("k"): k.get("v") for k in r.iter("tag")}
    if t.get("type") != "lanelet" or t.get("subtype", "road") not in ("road",):
        continue
    m = {mm.get("role"): int(mm.get("ref")) for mm in r.iter("member") if mm.get("type") == "way"}
    if "left" not in m or "right" not in m:
        continue
    lw, rw = list(W[m["left"]]), list(W[m["right"]])
    d = lambda a, b: math.dist(P[a], P[b])
    if d(lw[0], rw[0]) + d(lw[-1], rw[-1]) > d(lw[0], rw[-1]) + d(lw[-1], rw[0]):
        lw = lw[::-1]          # make bounds point the same way (follow right bound direction)
    cl = [((P[a][0] + P[b][0]) / 2, (P[a][1] + P[b][1]) / 2) for a, b in zip(
        [lw[int(i * (len(lw) - 1) / 9)] for i in range(10)], [rw[int(i * (len(rw) - 1) / 9)] for i in range(10)])]
    ln = sum(math.dist(cl[i], cl[i + 1]) for i in range(9))
    h0 = math.atan2(cl[1][1] - cl[0][1], cl[1][0] - cl[0][0])
    h1 = math.atan2(cl[-1][1] - cl[-2][1], cl[-1][0] - cl[-2][0])
    turn = abs((math.degrees(h1 - h0) + 180) % 360 - 180)
    L[int(r.get("id"))] = dict(lw=lw, rw=rw, lwid=m["left"], rwid=m["right"], cl=cl, len=ln, turn=turn, tags=t)

start_of, succ = {}, {k: [] for k in L}
for k, l in L.items():
    start_of.setdefault((l["lw"][0], l["rw"][0]), []).append(k)
for k, l in L.items():
    for j in start_of.get((l["lw"][-1], l["rw"][-1]), []):
        succ[k].append((j, l["len"]))
# lane change: neighbours sharing a dashed bound, same direction
by_way = {}
for k, l in L.items():
    by_way.setdefault(l["lwid"], []).append((k, "L"))
    by_way.setdefault(l["rwid"], []).append((k, "R"))
nlc = 0
for wid, lst in by_way.items():
    if len(lst) != 2 or "dashed" not in (WT[wid].get("subtype", "")):
        continue
    (a, sa), (b, sb) = lst
    if sa == sb:
        continue                # opposite directions share it with the same side
    for x, y in ((a, b), (b, a)):
        succ[x].append((y, 10.0))   # lane change cost
        nlc += 1


def lanelet_at(x, y, yaw):
    best, bd = None, 1e9
    for k, l in L.items():
        for i in range(9):
            (ax, ay), (bx, by) = l["cl"][i], l["cl"][i + 1]
            vx, vy = bx - ax, by - ay
            s = max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / max(vx * vx + vy * vy, 1e-9)))
            dd = math.hypot(ax + s * vx - x, ay + s * vy - y)
            hd = abs((math.degrees(math.atan2(vy, vx)) - yaw + 180) % 360 - 180)
            if hd < 60 and dd < bd:
                best, bd = k, dd
    return best, bd


def shortest(a, b):
    dist, prev, q = {a: 0.0}, {}, [(0.0, a)]
    while q:
        d, k = heapq.heappop(q)
        if k == b:
            path = [b]
            while path[-1] in prev:
                path.append(prev[path[-1]])
            return d, path[::-1]
        if d > dist.get(k, 1e18):
            continue
        for j, c in succ[k]:
            if j in ban and j != b:
                continue
            nd = d + c
            if nd < dist.get(j, 1e18):
                dist[j], prev[j] = nd, k
                heapq.heappush(q, (nd, j))
    return None, None


R = json.load(open(routef))
import os
_valid = set()
for sg in R["segments"]:
    _valid |= set(int(x) for x in sg.get("roads", []))
if os.environ.get("ONLY_VALID"):
    for k, l in L.items():
        try:
            rd = int(l["tags"].get("xodr_road", -1))
        except ValueError:
            rd = -1
        if rd not in _valid:
            ban.add(k)
stops = []
for s in R["stops"]:
    g = s["goal"]
    yaw = g.get("yaw_deg")
    if yaw is None:
        yaw = math.degrees(2 * math.atan2(g["qz"], g["qw"]))
    k, dd = lanelet_at(g["x"], g["y"], yaw)
    stops.append((s["name"], k, dd))
uturn_ll = {k for k, l in L.items() if l["turn"] > 120}
print(f"lanelets {len(L)}, lane-change links {nlc}, U-turn-like lanelets {sorted(uturn_ll)}, banned {sorted(ban)}")
for n, k, dd in stops:
    print(f"  stop {n}: lanelet {k} ({dd:.1f} m)")
segl = [float(s["length_m"]) for s in R["segments"]]
valid = set()
for sg in R["segments"]:
    valid |= set(int(x) for x in sg.get("roads", []))
cov = set(int(v[5:]) for v in R.get("cover_route", {}).get("order", []) if str(v).startswith("via_r")); valid |= cov
def road(k):
    try:
        return int(L[k]["tags"].get("xodr_road", -1))
    except ValueError:
        return -1
names = [s[0] for s in stops]
print("\nfrom -> to : loop(m) shortest(m) | U-turn lanelets used")
for i, (na, ka, _) in enumerate(stops):
    for j, (nb, kb, _) in enumerate(stops):
        if i == j:
            continue
        loop = sum(segl[(i + t) % len(segl)] for t in range((j - i) % len(segl)))
        d, path = shortest(ka, kb)
        if d is None:
            print(f"{na:>14} -> {nb:<14}: {loop:6.0f}   NO ROUTE")
            continue
        uu = [p for p in path if p == 52803]
        nv = sorted({road(p) for p in path if road(p) not in valid})
        nvm = sum(L[p]["len"] for p in path if road(p) not in valid)
        flag = "  <== shorter" if d < loop - 50 else ""
        print(f"{na:>9} -> {nb:<9}: loop {loop:5.0f} short {d:5.0f}{' LIBRARY-UTURN' if uu else ''} | off-loop {nvm:4.0f} m roads {nv}{flag}")

# ---- table: stops lying on each shortest path (ordered), for the judgement node
if os.environ.get("TABLE"):
    keys = [str(i + 1) for i in range(len(stops))]
    tab = {}
    for i, (na, ka, _) in enumerate(stops):
        for j, (nb, kb, _) in enumerate(stops):
            if i == j:
                continue
            d, path = shortest(ka, kb)
            if path is None:
                continue
            on = [keys[m] for p in path[1:-1] for m, (_, km, _) in enumerate(stops) if km == p and m not in (i, j)]
            tab[keys[i] + "-" + keys[j]] = {"m": round(d), "on": on}
    print("TABLE " + json.dumps(tab, ensure_ascii=False))
