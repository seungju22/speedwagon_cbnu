#!/usr/bin/env python3
"""Lanelet2 지도(.osm)만 가지고 정류장 사이 최단 경로 길이를 구한다 (lanelet2 라이브러리 없이).

이어짐 판정은 Lanelet2 와 같은 방식: 앞 레인렛의 왼쪽·오른쪽 경계 끝 점이 뒤 레인렛 경계 첫 점과 같은 노드면 이어짐.
차선 바꾸기는 안 봄 (Autoware 는 볼 수 있음 -> 여기서 길이 없다고 나와도 Autoware 는 갈 수 있을 수 있음).

    python3 tools/lanelet_route.py <lanelet2_map.osm> <platforms.yaml> 정류장id 정류장id ... [--loop]
    예) 반대 방향 순환 확인
    python3 tools/lanelet_route.py ../../규민/handoff3/map/maps/v33d/lanelet2_map.osm \
        ../../규민/handoff3/map/data/shuttle_platforms_v33d_r1_sprinter.yaml \
        main_gate_inner_se middle_gate_n lib_north lib_south_se back_gate_inner_nw yangseong_nw --loop
"""
import heapq
import math
import sys
import xml.etree.ElementTree as ET

import yaml


class LaneletMap:
    def __init__(self, osm):
        root = ET.parse(osm).getroot()
        self.nodes = {}
        for n in root.findall('node'):
            tg = {t.get('k'): t.get('v') for t in n.findall('tag')}
            if 'local_x' in tg:
                self.nodes[n.get('id')] = (float(tg['local_x']), float(tg['local_y']))
        ways = {w.get('id'): [nd.get('ref') for nd in w.findall('nd')] for w in root.findall('way')}
        # 반대 차선과 경계를 공유하면(share_bounds) 한쪽 레인렛에게는 그 경계가 거꾸로 된 선 (Lanelet2 inverted).
        # 공유 안 된 쪽 경계의 방향을 진행 방향으로 보고, 다른 쪽을 그 방향에 맞춰 뒤집는다
        use = {}
        for rel in root.findall('relation'):
            if any(t.get('k') == 'type' and t.get('v') == 'lanelet' for t in rel.findall('tag')):
                for m in rel.findall('member'):
                    if m.get('role') in ('left', 'right'):
                        use[m.get('ref')] = use.get(m.get('ref'), 0) + 1
        self.ll = {}
        for rel in root.findall('relation'):
            tg = {t.get('k'): t.get('v') for t in rel.findall('tag')}
            if tg.get('type') != 'lanelet' or tg.get('subtype', 'road') not in ('road', 'road_shoulder'):
                continue
            mem = {m.get('role'): m.get('ref') for m in rel.findall('member')}
            if 'left' not in mem or 'right' not in mem:
                continue
            L, Rr = list(ways[mem['left']]), list(ways[mem['right']])
            P = lambda i: self.nodes.get(i, (0.0, 0.0))
            same = math.dist(P(L[0]), P(Rr[0])) + math.dist(P(L[-1]), P(Rr[-1]))
            cross = math.dist(P(L[0]), P(Rr[-1])) + math.dist(P(L[-1]), P(Rr[0]))
            if cross < same:                      # 두 경계 방향이 반대 -> 공유된 쪽을 뒤집음
                if use.get(mem['left'], 1) > 1 and use.get(mem['right'], 1) <= 1:
                    L = L[::-1]
                else:
                    Rr = Rr[::-1]
            cl = ways.get(mem.get('centerline')) if mem.get('centerline') else None
            if cl and math.dist(P(cl[0]), P(L[0])) > math.dist(P(cl[-1]), P(L[0])):
                cl = cl[::-1]
            pts = [self.nodes[i] for i in cl] if cl else self._mid(L, Rr)
            self.ll[rel.get('id')] = {"L": L, "R": Rr, "pts": pts, "len": self._plen(pts),
                                      "Lw": mem['left'], "Rw": mem['right'],
                                      "uturn": tg.get('s77_uturn') or tg.get('s75_uturn')}
        start = {}
        for k, v in self.ll.items():
            start.setdefault((v["L"][0], v["R"][0]), []).append(k)
        self.succ = {k: start.get((v["L"][-1], v["R"][-1]), []) for k, v in self.ll.items()}
        # 옆 차선 (같은 방향, 경계 하나를 같이 씀) -> 차선 바꾸기. 4차로 구간(정문~도서관 북문)에 필요
        # 경계선 way 가 따로 있어도 점(좌표)이 같으면 옆 차선으로 봄
        key = lambda i: (round(self.nodes[i][0], 2), round(self.nodes[i][1], 2)) if i in self.nodes else i
        by_rpt = {}
        for k, v in self.ll.items():
            for i in v["R"]:
                by_rpt.setdefault(key(i), set()).add(k)
        self.side = {k: [] for k in self.ll}
        for k, v in self.ll.items():
            cnt = {}
            for i in v["L"]:
                for o in by_rpt.get(key(i), ()):
                    cnt[o] = cnt.get(o, 0) + 1
            for o, c in cnt.items():
                if o == k or c < 2:
                    continue
                w = self.ll[o]
                (ax, ay), (bx, by) = v["pts"][0], v["pts"][-1]
                (cx, cy), (dx, dy) = w["pts"][0], w["pts"][-1]
                if (bx - ax) * (dx - cx) + (by - ay) * (dy - cy) > 0:   # 같은 방향
                    if o not in self.side[k]:
                        self.side[k].append(o)
                    if k not in self.side[o]:
                        self.side[o].append(k)
        self.LANE_CHANGE_COST = 15.0

    def _mid(self, L, R):
        a = [self.nodes[i] for i in L]
        b = [self.nodes[i] for i in R]
        n = max(len(a), len(b))
        res = lambda p, i: p[min(len(p) - 1, round(i * (len(p) - 1) / (n - 1)))] if n > 1 else p[0]
        return [((res(a, i)[0] + res(b, i)[0]) / 2, (res(a, i)[1] + res(b, i)[1]) / 2) for i in range(n)]

    @staticmethod
    def _plen(p):
        return sum(math.dist(p[i], p[i + 1]) for i in range(len(p) - 1))

    def arc(self, lid, xy):
        """레인렛 가운데선 위에서 xy 에 가장 가까운 점까지의 길이"""
        p = self.ll[lid]["pts"]
        best, bs, acc = 1e18, 0.0, 0.0
        for i in range(len(p) - 1):
            (x0, y0), (x1, y1) = p[i], p[i + 1]
            seg = math.dist(p[i], p[i + 1]) or 1e-9
            t = max(0.0, min(1.0, ((xy[0] - x0) * (x1 - x0) + (xy[1] - y0) * (y1 - y0)) / seg ** 2))
            d = math.dist(xy, (x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
            if d < best:
                best, bs = d, acc + t * seg
            acc += seg
        return bs, best

    def locate(self, xy, yaw_deg, hint=None, tol=1.5):
        """xy·방향에 맞는 레인렛. 승강장 파일의 lanelet_id 는 그 파일을 만든 판 기준이라
        지도 판이 바뀌면(v33k -> v3.3zb 4차로) 틀릴 수 있음. hint 가 맞으면 그대로 씀"""
        def fit(k):
            p = self.ll[k]["pts"]
            s, d = self.arc(k, xy)
            acc = 0.0
            for i in range(len(p) - 1):
                seg = math.dist(p[i], p[i + 1])
                if acc + seg >= s or i == len(p) - 2:
                    h = math.degrees(math.atan2(p[i + 1][1] - p[i][1], p[i + 1][0] - p[i][0]))
                    break
                acc += seg
            dh = abs((h - yaw_deg + 180) % 360 - 180)
            return d, dh
        if hint and hint in self.ll:
            d, dh = fit(hint)
            if d < tol and dh < 30:
                return hint
        best = None
        for k in self.ll:
            d, dh = fit(k)
            if dh < 30 and (best is None or d < best[0]):
                best = (d, k)
        return best[1] if best else hint

    def route(self, a_lid, a_xy, b_lid, b_xy):
        """(길이, 레인렛 목록, 지나는 유턴들) 또는 None"""
        sa, _ = self.arc(a_lid, a_xy)
        sb, _ = self.arc(b_lid, b_xy)
        if a_lid == b_lid and sb > sa:
            return sb - sa, [a_lid], []
        first = self.ll[a_lid]["len"] - sa
        pq = [(first, a_lid, (a_lid,))]
        seen = set()
        while pq:
            d, cur, path = heapq.heappop(pq)
            if cur in seen and cur != a_lid:
                continue
            seen.add(cur)
            for nx in self.succ.get(cur, []):
                if nx == b_lid:
                    full = path + (nx,)
                    return d + sb, list(full), [self.ll[x]["uturn"] for x in full if self.ll[x]["uturn"]]
                if nx not in seen:
                    heapq.heappush(pq, (d + self.ll[nx]["len"], nx, path + (nx,)))
            for nx in self.side.get(cur, []):               # 차선 바꾸기 (옆 차선의 같은 자리로 건너감, 길이는 그대로)
                if nx == b_lid and len(path) > 1:
                    full = path + (nx,)
                    return d + sb - self.ll[nx]["len"] + self.LANE_CHANGE_COST, list(full), \
                        [self.ll[x]["uturn"] for x in full if self.ll[x]["uturn"]]
                if nx not in seen:
                    heapq.heappush(pq, (d + self.LANE_CHANGE_COST, nx, path + (nx,)))
        return None


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    loop = '--loop' in sys.argv
    osm, plat, ids = args[0], args[1], args[2:]
    m = LaneletMap(osm)
    P = {p['id']: p for p in yaml.safe_load(open(plat, encoding='utf-8'))['platforms']}
    seq = ids + ([ids[0]] if loop else [])
    total, ok = 0.0, True
    for a, b in zip(seq, seq[1:]):
        pa, pb = P[a], P[b]
        ga, gb = pa['base_link_goal'], pb['base_link_goal']
        la = m.locate((ga['x'], ga['y']), ga['yaw_deg'], str(pa['base_link_ref']['lanelet_id'][0]))
        lb = m.locate((gb['x'], gb['y']), gb['yaw_deg'], str(pb['base_link_ref']['lanelet_id'][0]))
        r = m.route(la, (ga['x'], ga['y']), lb, (gb['x'], gb['y']))
        if r is None:
            print(f'{a:20s} -> {b:20s}  경로 없음')
            ok = False
            continue
        total += r[0]
        print(f'{a:20s} -> {b:20s}  {r[0]:7.1f} m  레인렛 {len(r[1]):3d}개' + (f'  유턴 {r[2]}' if r[2] else ''))
    print(f'합계 {total:.1f} m' + ('' if ok else ' (끊긴 구간 있음)'))


if __name__ == '__main__':
    main()
