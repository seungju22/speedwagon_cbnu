#!/usr/bin/env python3
"""Lanelet2 지도에서 유턴 레인렛을 찾아 config/uturns_*.yaml 로 뽑는다.

    python3 tools/extract_uturns.py <lanelet2_map.osm> <out.yaml> [노선 파일.yaml]

- 유턴 표시 태그: 이름이 ..._uturn 으로 끝나는 태그 (s75_uturn, s77_uturn, s86_uturn ...). 판마다 이름이 바뀌어서 모두 봄
- 막힌 유턴(s86_blocked 등 '_blocked' 태그)은 뺌. v3.3zb 후문 섬 유턴은 현장 확인으로 막힘(규민 s88)
- 여러 조각(s86_piece 1/6 ...)으로 된 유턴은 한 유턴으로 묶어 처음 조각 들어가는 점 ~ 마지막 조각 나오는 점
- 이름: 노선 파일 uturn 목록의 lanelet 과 segments 의 via_uturn 이름으로 붙임. 못 붙이면 태그 값을 씀
뽑는 것: 들어가는 점(entry)·가운데(mid)·나오는 점(exit), 길이
"""
import math
import sys
import xml.etree.ElementTree as ET
from collections import OrderedDict

import yaml

KNOWN = {52803: "library_corner", 52806: "back_gate_island"}   # v3.3d~v3.3zb 레인렛 번호


def main(osm, out, route=None):
    root = ET.parse(osm).getroot()
    nodes = {}
    for n in root.findall('node'):
        tg = {t.get('k'): t.get('v') for t in n.findall('tag')}
        if 'local_x' in tg:
            nodes[n.get('id')] = (float(tg['local_x']), float(tg['local_y']))
    ways = {w.get('id'): [nd.get('ref') for nd in w.findall('nd')] for w in root.findall('way')}

    names = dict(KNOWN)
    if route:
        with open(route, encoding='utf-8') as f:
            r = yaml.safe_load(f)
        seg_names = [s.get('via_uturn') or s.get('uturn_back') for s in r.get('segments', [])]
        seg_names = [n for n in seg_names if n]
        for i, u in enumerate(r.get('uturn', []) or []):
            if 'lanelet' in u and i < len(seg_names):
                names[int(u['lanelet'])] = seg_names[i]

    groups = OrderedDict()
    for rel in root.findall('relation'):
        tg = {t.get('k'): t.get('v') for t in rel.findall('tag')}
        key = next((k for k in tg if k.endswith('_uturn')), None)
        if key is None:
            continue
        blocked = any(k.endswith('_blocked') for k in tg) or tg.get('s88') == 'blocked'
        cl = next((m.get('ref') for m in rel.findall('member') if m.get('role') == 'centerline'), None)
        if cl is None:
            continue
        piece = tg.get('s86_piece', '1/1').split('/')[0]
        groups.setdefault(tg[key], []).append((int(piece), int(rel.get('id')), blocked,
                                               [nodes[i] for i in ways[cl] if i in nodes]))
    found, skipped = [], []
    for val, parts in groups.items():
        parts.sort()
        first = parts[0][1]
        name = names.get(first, val)
        if any(p[2] for p in parts):
            skipped.append(name)
            continue
        pts = [p for part in parts for p in part[3]]
        length = sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
        r = lambda p: [round(p[0], 3), round(p[1], 3)]
        found.append({"name": name, "lanelet": first, "lanelets": [p[1] for p in parts],
                      "entry": r(pts[0]), "mid": r(pts[len(pts) // 2]), "exit": r(pts[-1]),
                      "length_m": round(length, 1), "note": val})
    with open(out, 'w', encoding='utf-8') as f:
        f.write(f"# {osm} 에서 tools/extract_uturns.py 로 뽑음. 막힌 유턴 뺌: {', '.join(skipped) or '없음'}\n")
        yaml.safe_dump({"uturns": found}, f, allow_unicode=True, sort_keys=False)
    print(f'{len(found)}개 -> {out} (막혀서 뺌: {skipped})')


if __name__ == '__main__':
    main(*sys.argv[1:4])
