#!/usr/bin/env python3
"""map_check.py - Lanelet2 로 지도를 직접 읽어 차선 연결/반대 차선 인식을 검사한다. (Autoware 를 켜지 않아도 됨)

사용 (ROS 환경을 source 한 터미널에서):
  python3 ~/map_check.py ~/autoware_map/OpenDriveMap_v33d_loop/lanelet2_map.osm
  python3 ~/map_check.py ~/autoware_map/OpenDriveMap_v33d_loop_shared/lanelet2_map.osm
두 결과를 비교한다. '앞뒤 연결'이 원본과 비슷하고 '반대 차선 인식'이 0보다 크면 성공.
"""
import sys

import lanelet2
from lanelet2.core import Lanelet

path = sys.argv[1]
proj = lanelet2.projection.UtmProjector(lanelet2.io.Origin(0.0, 0.0))
try:
    lmap, errs = lanelet2.io.loadRobust(path, proj)
    print(f"로드 완료. 경고/오류 {len(errs)}개")
    for e in list(errs)[:5]:
        print("  -", e)
except Exception as ex:
    print("로드 실패:", ex)
    sys.exit(1)
rules = lanelet2.traffic_rules.create(lanelet2.traffic_rules.Locations.Germany,
                                      lanelet2.traffic_rules.Participants.Vehicle)
graph = lanelet2.routing.RoutingGraph(lmap, rules)
n = len(lmap.laneletLayer)
follow = sum(len(graph.following(ll)) for ll in lmap.laneletLayer)
has_follow = sum(1 for ll in lmap.laneletLayer if len(graph.following(ll)) > 0)
left_adj = sum(1 for ll in lmap.laneletLayer if graph.adjacentLeft(ll) is not None)
right_adj = sum(1 for ll in lmap.laneletLayer if graph.adjacentRight(ll) is not None)
opp = 0
for ll in lmap.laneletLayer:
    try:
        others = [o for o in lmap.laneletLayer.findUsages(ll.leftBound.invert()) if o.id != ll.id]
        if others:
            opp += 1
    except Exception:
        pass
print(f"차선 수: {n}")
print(f"앞뒤 연결 수: {follow}  (뒤에 이어지는 차선이 있는 차선 {has_follow}개)")
print(f"같은 방향 옆 차선 인식: 좌 {left_adj} / 우 {right_adj}")
print(f"반대 차선 인식(왼쪽 경계 공유): {opp}")
lls = list(lmap.laneletLayer)
for k in (0, len(lls) // 3, 2 * len(lls) // 3):
    ll = lls[k]
    rs = graph.reachableSet(ll, 300.0, 0)
    print(f"차선 {ll.id} 에서 300 m 안에 도달 가능한 차선: {len(rs)}")
