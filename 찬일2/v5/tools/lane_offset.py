#!/usr/bin/env python3
"""주행 기록(셔틀 jsonl 의 pose)을 Lanelet2 지도와 맞대어 차가 차로 가운데서 얼마나 벗어났는지 본다.

    python3 tools/lane_offset.py <lanelet2_map.osm> <shuttle_log.jsonl> [--width 2.0] [--csv out.csv]

- 차로 = 위치·방향(±35도)이 맞는 레인렛 중 가장 가까운 것
- 옆 벗어남 = 레인렛 가운데선에서 왼쪽(+)/오른쪽(-) 거리
- 차 옆면이 차로 경계를 넘으면(|벗어남| > (차로폭 - 차폭)/2) "넘음"으로 표시 -> 왼쪽 넘음이 중앙선 쪽
결과로 "계획 경로(레인렛) 자체가 이상한지" 대신 "차가 레인렛을 잘 따라갔는지"를 가린다.
"""
import json
import math
import sys
import os
from collections import defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lanelet_route import LaneletMap   # noqa: E402

GRID = 20.0


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    width = float(sys.argv[sys.argv.index("--width") + 1]) if "--width" in sys.argv else 2.0
    csv = sys.argv[sys.argv.index("--csv") + 1] if "--csv" in sys.argv else None
    m = LaneletMap(args[0])
    grid = defaultdict(set)
    for k, l in m.ll.items():
        for x, y in l["pts"]:
            grid[(int(x // GRID), int(y // GRID))].add(k)
    poses = []
    for line in open(args[1], encoding="utf-8"):
        try:
            e = json.loads(line)
        except ValueError:
            continue
        if e.get("event") == "pose" and e.get("x") is not None:
            poses.append(e)
    rows = []
    for e in poses:
        x, y, yaw = e["x"], e["y"], e.get("yaw")
        gx, gy = int(x // GRID), int(y // GRID)
        cands = set()
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                cands |= grid.get((gx + dx, gy + dy), set())
        best = None
        for k in cands:
            p = m.ll[k]["pts"]
            for i in range(len(p) - 1):
                (x0, y0), (x1, y1) = p[i], p[i + 1]
                seg = math.dist(p[i], p[i + 1]) or 1e-9
                t = max(0.0, min(1.0, ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / seg ** 2))
                d = math.dist((x, y), (x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
                h = math.degrees(math.atan2(y1 - y0, x1 - x0))
                if yaw is not None and abs((h - yaw + 180) % 360 - 180) > 35:
                    continue
                if best is None or d < best[0]:
                    side = (x1 - x0) * (y - y0) - (y1 - y0) * (x - x0)      # + = 왼쪽
                    L = [m.nodes[n] for n in m.ll[k]["L"]]
                    R = [m.nodes[n] for n in m.ll[k]["R"]]
                    w = min(math.dist(a, b) for a in L[:1] + L[-1:] for b in R)
                    best = (d, k, math.copysign(d, side), w)
        if best is None:
            rows.append((e["t"], x, y, None, None, None, "차로 못 찾음"))
            continue
        d, k, off, w = best
        lim = (w - width) / 2
        flag = ("왼쪽(중앙선 쪽) 넘음" if off > lim else "오른쪽 넘음") if abs(off) > lim and w > width + 0.3 else ""
        rows.append((e["t"], x, y, k, round(off, 2), round(w, 2), flag))
    if csv:
        with open(csv, "w", encoding="utf-8") as f:
            f.write("t,x,y,lanelet,offset_m,lane_w,flag\n")
            for r in rows:
                f.write(",".join("" if v is None else str(v) for v in r) + "\n")
    offs = [r[4] for r in rows if r[4] is not None]
    bad = [r for r in rows if r[6]]
    print(f"위치 {len(rows)}개, 차폭 {width} m")
    if offs:
        print(f"벗어남 평균 {sum(offs) / len(offs):+.2f} m, 절댓값 최대 {max(map(abs, offs)):.2f} m (+ = 왼쪽)")
    print(f"차로 넘은 위치 {len(bad)}개")
    t0 = rows[0][0] if rows else 0
    run = None
    for r in bad + [None]:                       # 붙어 있는 구간끼리 묶어서 보여 줌
        if r is not None and run and r[0] - run[-1][0] <= 3:
            run.append(r)
            continue
        if run:
            mx = max(run, key=lambda q: abs(q[4] or 0))
            print(f"  +{run[0][0] - t0:6.0f}s ~ +{run[-1][0] - t0:6.0f}s  ({mx[1]:.0f}, {mx[2]:.0f}) 레인렛 {mx[3]}  최대 {mx[4]:+.2f} m  {mx[6]}")
        run = [r] if r is not None else None


if __name__ == "__main__":
    main()
