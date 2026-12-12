#!/usr/bin/env python3
"""share_bounds.py - 반대 방향 차선이 기하학적으로 맞닿은 경계선을 하나의 way 로 합친다.
원본은 건드리지 않고 새 파일을 쓴다.
사용: python3 share_bounds.py <원본.osm> <출력.osm>
"""
import math
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict

TOL_END = 0.30     # 끝점이 이 거리 안에서 맞닿아야 함 (m)
TOL_SIDE = 0.15    # 두 선이 이 거리 안에서 겹쳐야 함 (m)

src, dst = sys.argv[1], sys.argv[2]
tree = ET.parse(src)
root = tree.getroot()
xy = {}
for n in root.findall('node'):
    d = {t.get('k'): t.get('v') for t in n.findall('tag')}
    xy[n.get('id')] = (float(d['local_x']), float(d['local_y']))
ways = {w.get('id'): w for w in root.findall('way')}
wpts = {i: [xy[nd.get('ref')] for nd in w.findall('nd')] for i, w in ways.items()}
lanelets = []
for rel in root.findall('relation'):
    d = {t.get('k'): t.get('v') for t in rel.findall('tag')}
    if d.get('type') != 'lanelet':
        continue
    mem = {m.get('role'): m for m in rel.findall('member')}
    lanelets.append((rel, mem['left'], mem['right']))
owner = defaultdict(list)           # way id -> [(lanelet index, role)]
for i, (rel, l, r) in enumerate(lanelets):
    owner[l.get('ref')].append((i, 'left'))
    owner[r.get('ref')].append((i, 'right'))


def dpp(p, poly):
    b = 1e9
    for k in range(len(poly) - 1):
        ax, ay = poly[k]; bx, by = poly[k + 1]; dx, dy = bx - ax, by - ay
        L = dx * dx + dy * dy
        t = 0 if L == 0 else max(0, min(1, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
        b = min(b, math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy))
    return b


def close(a, b, tol):
    return math.hypot(a[0] - b[0], a[1] - b[1]) <= tol


grid = defaultdict(list)
for i, P in wpts.items():
    grid[(round(P[0][0] / 2), round(P[0][1] / 2))].append(i)

merged = {}                          # 버려질 way -> 대표 way
for x, P in wpts.items():
    if x in merged:
        continue
    end = P[-1]
    cand = set()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            cand.update(grid.get((round(end[0] / 2) + dx, round(end[1] / 2) + dy), []))
    for y in cand:
        if y == x or y in merged or x in merged.values() and y in merged.values():
            continue
        Q = wpts[y]
        if not (close(P[0], Q[-1], TOL_END) and close(P[-1], Q[0], TOL_END)):
            continue
        if max(dpp(p, Q) for p in P) > TOL_SIDE or max(dpp(q, P) for q in Q) > TOL_SIDE:
            continue
        if {i for i, _ in owner[x]} & {i for i, _ in owner[y]}:
            continue
        merged[y] = x
        break

# 대표 way 가 다른 way 로 다시 버려지지 않게 정리
for y in list(merged):
    x = merged[y]
    while x in merged:
        x = merged[x]
    merged[y] = x
for rel, l, r in lanelets:
    for m in (l, r):
        if m.get('ref') in merged:
            m.set('ref', merged[m.get('ref')])
for y in merged:
    root.remove(ways[y])
tree.write(dst, encoding='UTF-8', xml_declaration=True)

used = defaultdict(int)
for rel, l, r in lanelets:
    used[l.get('ref')] += 1; used[r.get('ref')] += 1
shared = sum(1 for v in used.values() if v >= 2)
lanes_with_shared = sum(1 for rel, l, r in lanelets if used[l.get('ref')] >= 2 or used[r.get('ref')] >= 2)
print(f"lanelets {len(lanelets)}  merged way pairs {len(merged)}  shared bounds {shared}")
print(f"lanelets that now have a shared bound: {lanes_with_shared} ({100 * lanes_with_shared / len(lanelets):.0f}%)")
