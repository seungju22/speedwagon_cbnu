"""11/16: 인지 시나리오 자리 계산(지도 좌표, y 위쪽. CARLA 는 x, -y).

목적: 시나리오 자리를 '순환 구간 번호 + 구간 안 거리 s + 노선 가운데 선에서 옆 거리 lat(왼쪽 +)'으로 적고,
      판이 바뀌어도 같은 이름으로 다시 계산·검사하려고 씀. CARLA get_waypoint 는 안 씀(면 판정 함정, 11/14).

구조
- build_cache(): Lanelet2 osm + 순환 구간 레인렛 열(l2_route.json) + 정류장 자세(stops json) -> 구간마다 0.5 m 점 열(JSON)
  .venv-carla python 으로 돈다(map/scripts/s88_newroads.L2 가 carla·shapely 를 씀)
- Route(cache): at(seg, s, lat) -> (x, y, heading), project(seg, x, y) -> (s, lat)
  실행기(CARLA 클라이언트)는 캐시 JSON 만 읽음(Lanelet2 파서 안 씀)
"""
import json, math, os, sys

C = os.path.expanduser("~/campus_mobility_sim")


def build_cache(osm, route_json, stops_json, out, label):
    sys.path.insert(0, C + "/map/scripts")
    import s88_newroads as NR
    from shapely.geometry import LineString, Point
    import hashlib
    l2 = NR.L2(open(osm).read())
    R = json.load(open(route_json))["h"]["segments"]; ST = json.load(open(stops_json))
    segs = []
    for k, sg in enumerate(R, 1):
        pts = []
        for lid in sg["ids"]:
            c = l2.center(str(lid)); pts += c if not pts else c[1:]
        ls = LineString(pts); a, b = ST[sg["frm"]], ST[sg["to"]]
        s0, s1 = ls.project(Point(a["x"], a["y"])), ls.project(Point(b["x"], b["y"]))
        n = int((s1 - s0) / 0.5)
        dense = [ls.interpolate(s0 + i * 0.5).coords[0] for i in range(n + 1)]
        # 레인렛별 구간 안 s 범위(속도 표·접합부 찾기용)
        spans = []
        for lid in sg["ids"]:
            c = LineString(l2.center(str(lid)))
            p0, p1 = ls.project(Point(c.coords[0])) - s0, ls.project(Point(c.coords[-1])) - s0
            tg = l2.tags(str(lid))
            spans.append(dict(id=int(lid), s0=round(p0, 2), s1=round(p1, 2), road=tg.get("xodr_road"), speed=tg.get("speed_limit"),
                              ped=tg.get("participant:pedestrian")))
        segs.append(dict(k=k, frm=sg["frm"], to=sg["to"], length=round(n * 0.5, 1), pts=[[round(x, 3), round(y, 3)] for x, y in dense], lanelets=spans))
    h = hashlib.sha256(open(osm, "rb").read()).hexdigest()[:16]
    json.dump(dict(label=label, osm=osm, osm_sha16=h, route_json=route_json, stops_json=stops_json, step=0.5, segments=segs),
              open(out, "w"), ensure_ascii=False)
    return out


class Route:
    def __init__(self, cache):
        self.d = json.load(open(cache)); self.S = {s["k"]: s for s in self.d["segments"]}

    def at(self, seg, s, lat=0.0):
        P = self.S[seg]["pts"]; st = self.d["step"]
        i = max(0, min(len(P) - 2, int(s / st))); f = (s - i * st) / st
        (x0, y0), (x1, y1) = P[i], P[i + 1]
        h = math.atan2(y1 - y0, x1 - x0)
        x, y = x0 + (x1 - x0) * f, y0 + (y1 - y0) * f
        return x - math.sin(h) * lat, y + math.cos(h) * lat, h

    def project(self, seg, x, y):
        return self.project3(seg, x, y)[:2]

    def project3(self, seg, x, y):
        """(s, lat, d): d = 노선 점 열까지 실제 거리(구간 끝 밖이면 lat 보다 큼)"""
        P = self.S[seg]["pts"]; st = self.d["step"]; best = (1e9, 0, 0)
        for i in range(len(P) - 1):
            (x0, y0), (x1, y1) = P[i], P[i + 1]; dx, dy = x1 - x0, y1 - y0; L2 = dx * dx + dy * dy or 1e-9
            t = max(0.0, min(1.0, ((x - x0) * dx + (y - y0) * dy) / L2))
            px, py = x0 + dx * t, y0 + dy * t; d = math.hypot(x - px, y - py)
            if d < best[0]:
                L = math.sqrt(L2); lat = (dx * (y - y0) - dy * (x - x0)) / L
                best = (d, i * st + t * st, lat)
        return best[1], best[2], best[0]

    def length(self, seg):
        return self.S[seg]["length"]


if __name__ == "__main__":
    # 사용: python scn_geom.py build <osm> <l2_route.json> <stops.json> <out.json> <판 이름>
    if sys.argv[1] == "build":
        print(build_cache(*sys.argv[2:7]))
