#!/usr/bin/env python3
"""반대 방향 순환 노선 파일을 만든다 (규민 승강장 파일 + 지도에서 구한 구간 길이).

    python3 tools/make_reverse_route.py <lanelet2_map.osm> <platforms.yaml> <out.yaml> [--id 이름]

순서: 정문 안쪽(동남행) -> 개성재 -> 도서관 북문 -> (모서리 유턴) -> 도서관 남문(이쪽) -> (후문 섬 유턴)
      -> 후문 안쪽(북서행) -> 양성재(건너편) -> 정문 안쪽
개성재·도서관 북문은 승강장이 한 곳뿐이라 정방향 셔틀과 같은 자리를 씀 (fleet.py 가 순서를 정함).
구간 길이는 tools/lanelet_route.py 로 구한 가운데선 길이 (정방향에서 노선 파일과 1% 안팎으로 맞음).
이 파일은 판단 쪽이 만든 후보임. 맵 담당(규민) 확인 전에는 차체 검사·CARLA 주행을 안 한 상태.

12/15 CARLA 시험에서 고침: 지도에 차 통행 금지(participant:vehicle=no, 예: 후문 섬 유턴 막음 s86_blocked)로
표시된 레인렛은 Autoware 가 경로로 안 씀 ("The planned route is empty"). 이제 그런 레인렛은 빼고 길을 찾음.
막힌 것을 빼면 길이 없는 구간은 경고하고, 막힌 것을 넣은 길이로 적어 둠(Autoware 가 스스로 돌아가는 길을 찾을 수 있음.
개성재 -> 도서관 북문은 CARLA 에서 이렇게 돌아서 감). 후문은 안쪽 북서행 승강장으로 갈 길이 없어 정방향과 같은
후문 안쪽 동남행(back_gate_inner_se)을 씀.
"""
import argparse
import hashlib
import math
import os
import sys

import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lanelet_route import LaneletMap      # noqa: E402

ORDER = ["main_gate_inner_nw", "middle_gate_n", "lib_north", "lib_south_se", "back_gate_inner_se", "yangseong_nw"]
VIA_AHEAD_M = 1.35       # 정방향 노선 파일처럼 경유점은 목표 1.35 m 앞


def sha16(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()[:16]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('osm')
    ap.add_argument('platforms')
    ap.add_argument('out')
    ap.add_argument('--id', default='circulation_v33d_reverse')
    ap.add_argument('--order', default=','.join(ORDER),
                    help='정류장 순서. v3.3zb 는 정문 안쪽 남동쪽(main_gate_inner_se)에 캠퍼스 안에서 갈 길이 없어 '
                         'main_gate_inner_nw 로 바꿔 씀')
    a = ap.parse_args()
    order = a.order.split(',')
    m = LaneletMap(a.osm)
    import xml.etree.ElementTree as ET
    tags = {r.get('id'): {t.get('k'): t.get('v') for t in r.findall('tag')} for r in ET.parse(a.osm).getroot().findall('relation')}
    blocked = {k for k in m.ll if tags.get(k, {}).get('participant:vehicle') == 'no'}
    full_succ, full_side = m.succ, m.side
    open_succ = {k: [x for x in v if x not in blocked] for k, v in m.succ.items()}
    open_side = {k: [x for x in v if x not in blocked] for k, v in m.side.items()}
    P = {p['id']: p for p in yaml.safe_load(open(a.platforms, encoding='utf-8'))['platforms']}
    stops, segs = [], []
    for pid in order:
        p = P[pid]
        g = p['base_link_goal']
        yaw = g['yaw_deg']
        vx = g['x'] + VIA_AHEAD_M * math.cos(math.radians(yaw))
        vy = g['y'] + VIA_AHEAD_M * math.sin(math.radians(yaw))
        stops.append({"platform": pid, "name": f'{p["name"]}({p.get("side", "")})', "action": "stop_if_requested",
                      "via": {"x": round(vx, 3), "y": round(vy, 3), "yaw_deg": round(yaw, 2)},
                      "goal": {"x": g['x'], "y": g['y'], "z": 0.0, "yaw_deg": yaw, "qz": g['qz'], "qw": g['qw']}})
    total = 0.0
    for i, pid in enumerate(order):
        nid = order[(i + 1) % len(order)]
        pa, pb = P[pid], P[nid]
        ga, gb = pa['base_link_goal'], pb['base_link_goal']
        la = m.locate((ga['x'], ga['y']), ga['yaw_deg'], str(pa['base_link_ref']['lanelet_id'][0]))
        lb = m.locate((gb['x'], gb['y']), gb['yaw_deg'], str(pb['base_link_ref']['lanelet_id'][0]))
        m.succ, m.side = open_succ, open_side
        r = m.route(la, (ga['x'], ga['y']), lb, (gb['x'], gb['y']))
        note = None
        if r is None:
            m.succ, m.side = full_succ, full_side
            r = m.route(la, (ga['x'], ga['y']), lb, (gb['x'], gb['y']))
            if r is None:
                sys.exit(f'{pid} -> {nid} 경로 없음')
            bl = [x for x in r[1] if x in blocked]
            note = f'차 통행 금지 레인렛 {bl} 를 지나야 함 -> Autoware 가 다른 길로 돌아갈 수 있음 (길이 다를 수 있음)'
            print(f'경고: {pid} -> {nid}: {note}')
        seg = {"frm": pid, "to": nid, "length_m": round(r[0], 1), "lanelets": [int(x) for x in r[1]]}
        if note:
            seg["note"] = note
        if r[2]:
            seg["uturns"] = r[2]
        segs.append(seg)
        total += r[0]
    out = {
        "id": a.id, "direction": "reverse",
        "platforms_file": os.path.relpath(a.platforms), "platforms_sha256_16": sha16(a.platforms),
        "lanelet2_sha256_16": sha16(a.osm),
        "note": "반대 방향 순환 후보 (판단 쪽이 tools/make_reverse_route.py 로 만듦). 구간 길이는 레인렛 가운데선 기준. "
                "차 통행 금지 레인렛 뺌(12/15). 정문·개성재·도서관 북문·후문은 정방향과 같은 승강장. "
                "12/15 CARLA: 정문 -> 개성재 -> 북문 -> 남문 확인, 남문 -> 후문(옛 북서행 승강장)은 막혀 고침, 다시 달려 볼 것",
        "stops": stops, "length_m": round(total, 1), "segments": segs,
    }
    with open(a.out, 'w', encoding='utf-8') as f:
        f.write('# 반대 방향 순환 노선 v3.3zb 후보. tools/make_reverse_route.py 로 만듦\n')
        yaml.safe_dump(out, f, allow_unicode=True, sort_keys=False)
    print(f'{a.out}: {len(stops)}곳, 한 바퀴 {total:.1f} m')
    for s_ in segs:
        print(f'  {s_["frm"]:20s} -> {s_["to"]:20s} {s_["length_m"]:7.1f} m {s_.get("uturns", "")}')


if __name__ == '__main__':
    main()
