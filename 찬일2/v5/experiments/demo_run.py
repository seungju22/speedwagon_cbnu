#!/usr/bin/env python3
"""판단 + 성주 안전 감시를 가짜 시뮬레이터에서 한 번 돌려 보는 시연 (CARLA·Autoware 없이).

    python3 experiments/demo_run.py          # 로그를 터미널에, 속도 기록을 experiments/results/demo_speed.csv 로

장면: 정문에서 출발 -> 양성재 호출 -> 탑승, 도서관 북문 도착지 -> 가는 길에 보행자가 차로에 섬
      -> 도서관 북문에서 목표 5 m 앞 정지(도착 신호 없음) -> 개성재 도착지 -> 유턴 앞 맞은편 차 -> 개성재
"""
import csv
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from shuttle.core import Params   # noqa: E402
from shuttle.sim import Sim       # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "demo_speed.csv")


def main():
    s = Sim(Params(IDLE_MODE="stay"), control=True, quiet=False)
    rows = []

    def rec(sim):
        if int(sim.clock.now() * 10) % 5 == 0:
            rows.append((round(sim.clock.now(), 1), round(sim.B.speed() * 3.6, 2), sim.core.state, sim.ctrl.state["state"]))
    s.hooks.append(rec)
    dwell = lambda k: (lambda s: s.core.state == "DWELL" and s.core.dwell_key == k)   # noqa: E731

    print("\n=== 1. 양성재(2) 호출 ===")
    s.cmd("call", "2")
    s.run(1500, until=dwell("2"))
    print("\n=== 2. 탑승, 도착지 도서관 북문(5). 가는 길에 보행자가 차로에 30초 서 있음 ===")
    s.cmd("dest", "5")
    s.run(120)
    x, y, _ = s.B.xy_at(s.B.s_now() + 25)
    t = s.clock.now()
    s.B.scripted_objects.append({"id": "ped", "cls": "pedestrian", "x": x, "y": y, "t0": t, "t1": t + 30})
    s.B.short_stop_m = 5.0                       # 도서관 북문에서는 목표 5 m 앞에 서고 도착 신호가 안 옴
    s.run(2500, until=dwell("5"))
    s.B.short_stop_m = 0.0
    print("\n=== 3. 도착지 개성재(6). 도서관 모서리 유턴 앞에 맞은편 차 ===")
    s.cmd("dest", "6")
    u = next(u for u in s.R.uturns if u["name"] == "library_corner")
    while math.dist(s.B.pose()[:2], u["entry"]) > 32:
        s.step()
    t = s.clock.now()
    s.B.scripted_objects.append({"id": "car", "cls": "car", "x": u["mid"][0] + 20, "y": u["mid"][1],
                                 "vx": -3.0, "vy": 0.0, "t0": t, "t1": t + 20})
    s.run(1500, until=dwell("6"))
    s.run(10)

    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT.replace("demo_speed.csv", "demo_log.jsonl"), "w", encoding="utf-8") as f:   # 실제 노드와 같은 기록 형식
        for e in s.core.log:
            f.write(json.dumps(e, ensure_ascii=False) + "\n")
    with open(OUT, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "kmh", "judge", "control"])
        w.writerows(rows)
    print(f"\n속도 기록 {OUT} ({len(rows)}줄)")
    keys = ("served_station", "served_dest", "stop_reason", "arrive_near", "arrive", "uturn_hold", "uturn_release",
            "pass_via_point")
    print("\n=== 사건 ===")
    for e in s.core.log:
        if e["event"] in keys or e["event"].startswith("watchdog"):
            extra = {k: v for k, v in e.items() if k not in ("t", "event", "stop", "stop_name")}
            print(f'{e["t"]:7.1f}s  {e["event"]:15s} {e.get("stop_name") or "":6s} {extra}')


if __name__ == "__main__":
    main()
