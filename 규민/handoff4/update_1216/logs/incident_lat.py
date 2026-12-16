"""12/16 15:29 녹화 사건 기록(찬일2/v5/docs/issues/1216_control, 읽기만)의 셔틀·교내 차 좌표를 동결 v3.3zb 에 대어
그 점을 담는 차 레인렛 가운데 선과의 옆 거리(그 점을 담는 레인렛 중 가장 작은 값)를 셈. 입력은 사건 앞뒤만 뽑은 두 기록 파일 전체.
로컬 ~/campus_mobility_sim 의 map/scripts/s88_newroads.py(레인렛 읽기)와 동결 v3.3zb 를 씀. 결과 incident_lat.txt"""
import sys, csv, math
from pathlib import Path
H = Path.home()/'campus_mobility_sim'; sys.path.insert(0, str(H/'integration/logs/s88/build')); sys.path.insert(0, str(H/'map/scripts'))
import s88_newroads as NR
from shapely.geometry import Point, Polygon, LineString
from shapely.strtree import STRtree
l2 = NR.L2((H/'map/maps/v33zb/lanelet2_map.osm').read_text())
D = Path.home()/'speedwagon_cbnu/찬일2/v5/docs/issues/1216_control'
ids, polys, cls = [], [], []
for l, (m, *_ ) in l2.RELS.items():
    if m.get('subtype') not in (None, 'road'): continue
    if m.get('participant:vehicle') == 'no': continue
    try:
        L_, R_ = l2.bounds(l); P = Polygon([l2.P(x)[:2] for x in L_] + [l2.P(x)[:2] for x in R_[::-1]]).buffer(0)
        c = [l2.P(n)[:2] for n in l2.WAYS[m['centerline']][0]] if 'centerline' in m else [p[:2] for p in l2.center(l)]
    except Exception: continue
    ids.append(l); polys.append(P); cls.append(LineString(c))
T = STRtree(polys)
def lat(x, y):
    p = Point(x, y); best = None
    for i in T.query(p):
        i = int(i)
        if polys[i].contains(p):
            d = cls[i].distance(p)
            if best is None or d < best[0]: best = (d, ids[i])
    return best
sh = [(float(r['t']), float(r['x']), float(r['y'])) for r in csv.DictReader(open(D/'sv_tick_excerpt.csv'))]
cars = {}
for r in csv.DictReader(open(D/'gt_objects_excerpt.csv')):
    cars.setdefault(r['aid'], []).append((float(r['x']), float(r['y'])))
a = [lat(x, y) for _, x, y in sh]; a = [z for z in a if z]
print(f'셔틀 틱 {len(sh)} 중 차 레인렛 안 {len(a)}, 가운데 선 옆 최대 {max(z[0] for z in a):.2f} m')
# 사건 A: 셔틀 정지 (214.7, 581.8), 서 있던 차 19825 (215.2, 573.1)
print('사건 A 셔틀 정지 자리', lat(214.7, 581.8), '서 있던 차 19825 자리', lat(215.2, 573.1))
for k, v in cars.items():
    b = [lat(x, y) for x, y in v]; b = [z for z in b if z]
    print(f'차 {k} 점 {len(v)} 중 차 레인렛 안 {len(b)}, 가운데 선 옆 최대 {max(z[0] for z in b):.2f} m' if b else f'차 {k} 레인렛 안 0')
