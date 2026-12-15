#!/usr/bin/env python3
"""노선 모양(실제 도로 가운데선)을 Lanelet2 지도에서 뽑아 패널 노선도용 JSON 으로 저장.

    python3 tools/make_route_path.py <lanelet2_map.osm> [출력.json]
    예) python3 tools/make_route_path.py ../../규민/handoff4/map/maps/v33zb/lanelet2_map.osm

정류장 목표점 -> (구간 경유점) -> 다음 정류장 목표점을 레인렛 최단 경로로 잇고 가운데선 점을 2 m 간격으로 남김.
출력 {"route_id", "legs": {"1": [[x,y],...], ...}} 를 config/routes/<노선 파일 이름>_path.json 으로 (패널이 읽음)
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from lanelet_route import LaneletMap          # noqa: E402
from shuttle.stops import Route               # noqa: E402


def piece(m, lid, s0, s1):
    """레인렛 lid 가운데선의 s0~s1 구간 점들"""
    p = m.ll[lid]["pts"]
    out, acc = [], 0.0
    for i in range(len(p) - 1):
        seg = math.dist(p[i], p[i + 1]) or 1e-9
        for t in (0.0,):
            pass
        a, b = acc, acc + seg
        if b >= s0 and a <= s1:
            for s in (max(a, s0), min(b, s1)):
                t = (s - a) / seg
                out.append((p[i][0] + t * (p[i + 1][0] - p[i][0]), p[i][1] + t * (p[i + 1][1] - p[i][1])))
        acc = b
    return out


def leg_points(m, a, b):
    """a, b = (x, y, yaw_deg)"""
    la = m.locate(a[:2], a[2])
    lb = m.locate(b[:2], b[2])
    r = m.route(la, a[:2], lb, b[:2])
    if r is None:
        return None, 0.0
    length, lids, _ = r
    sa, _ = m.arc(la, a[:2])
    sb, _ = m.arc(lb, b[:2])
    pts = []
    for i, lid in enumerate(lids):
        s0 = sa if i == 0 else 0.0
        s1 = sb if i == len(lids) - 1 else m.ll[lid]["len"]
        if len(lids) == 1:
            s0, s1 = sa, sb
        pts += piece(m, lid, s0, s1)
    return pts, length


def thin(pts, step=2.0):
    out = [pts[0]]
    for p in pts[1:]:
        if math.dist(p, out[-1]) >= step:
            out.append(p)
    if math.dist(pts[-1], out[-1]) > 0.1:
        out.append(pts[-1])
    return [[round(x, 2), round(y, 2)] for x, y in out]


def main():
    osm = sys.argv[1]
    R = Route()
    m = LaneletMap(osm)
    yaw = lambda q: math.degrees(2 * math.atan2(q[2], q[3]))   # noqa: E731
    legs, total = {}, 0.0
    for i, k in enumerate(R.order):
        n = R.order[(i + 1) % len(R.order)]
        g0, g1 = R.locations[k]["goal"], R.locations[n]["goal"]
        seq = [(g0[0], g0[1], yaw(g0))] + list(R.seg_vias.get(k, [])) + [(g1[0], g1[1], yaw(g1))]
        pts, L = [], 0.0
        for a, b in zip(seq, seq[1:]):
            p, l = leg_points(m, a, b)
            if p is None:
                print(f"{k}->{n}: 경로 없음 ({a} -> {b})")
                sys.exit(1)
            pts += p
            L += l
        legs[k] = thin(pts)
        total += L
        print(f"{R.name(k)} -> {R.name(n)}: {L:7.1f} m (노선 파일 {R.leg_m[k]:7.1f} m), 점 {len(legs[k])}")
    print(f"합계 {total:.1f} m (노선 파일 {R.loop_m:.1f} m)")
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(R.path)[0] + "_path.json"
    with open(out, "w", encoding="utf-8") as f:
        json.dump({"route_id": R.id, "source": os.path.basename(os.path.dirname(osm)), "legs": legs}, f)
    print("저장:", out)


if __name__ == "__main__":
    main()
