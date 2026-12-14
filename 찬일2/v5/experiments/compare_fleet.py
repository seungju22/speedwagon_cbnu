#!/usr/bin/env python3
"""차 대수·방향 비교: 1대 / 2대 같은 방향 / 2대 반대 방향 (가짜 시뮬레이터).

    python3 experiments/compare_fleet.py              # 수요 3가지 x 방식 3가지 x seed 5
결과: experiments/results/fleet_summary.csv, fleet_summary.md, fleet_compare.png

반대 방향일 때 승객은 정류장 패널의 도착 예상(▲ / ▼ 각각 "셔틀 도착 + 타고 가는 시간")을 보고 빠른 쪽 버튼을 누른다고 가정.
반대 방향 노선은 config/routes/circulation_v33zb_reverse_sprinter.yaml (v3.3zb, 정문은 같은 쪽 승강장) (판단 쪽이 지도에서 만든 후보, 맵 담당 확인 전).
대기 정책은 2대가 한곳에 몰리지 않게 둘 다 "제자리 대기".
"""
import argparse
import csv
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
sys.path.insert(0, HERE)
from compare_policies import DEMANDS, CAPACITY, BOARD_SEC, ALIGHT_SEC, make_passengers, pctl, OUT   # noqa: E402
from shuttle.core import Params            # noqa: E402
from shuttle.fleet import FleetSim         # noqa: E402

MODES = {"1대": "single", "2대 같은 방향": "same", "2대 반대 방향": "opposite"}


class FleetPassengers:
    def __init__(self, fleet, pax):
        self.f = fleet
        self.future = sorted(pax, key=lambda p: p["t_arr"])
        self.waiting = {k: [] for k in "123456"}
        self.riders = {v.name: [] for v in fleet.vehicles}
        self.work = {v.name: None for v in fleet.vehicles}
        self.served = {v.name: None for v in fleet.vehicles}

    def choose(self, p):
        f = self.f
        if f.mode != "opposite":
            return None
        best = None
        for v in f.vehicles:
            t = v.core.eta_sec(p["o"]) + v.R.loop_dist(p["o"], p["d"]) / v.core.P.EST_SPEED
            if best is None or t < best[0]:
                best = (t, v.name)
        return best[1]

    def eligible(self, p, v):
        return p["dir"] in (None, v.name)

    def __call__(self, f):
        now = f.clock.now()
        while self.future and self.future[0]["t_arr"] <= now:
            p = self.future.pop(0)
            p["dir"] = self.choose(p)
            self.waiting[p["o"]].append(p)
        open_at = {v.name: (v.core.dwell_key if v.core.state == "DWELL" and v.core.door_open else None)
                   for v in f.vehicles}
        # 호출 버튼 누르기
        for k, q in self.waiting.items():
            if not q:
                continue
            dirs = {p["dir"] for p in q}
            for d in dirs:
                cands = [v for v in f.vehicles if d in (None, v.name)]
                if any(open_at[v.name] == k for v in cands):
                    continue
                if any((v.core.requests.get(k) or {}).get("station") for v in cands):
                    continue
                f.call(k, None if d is None else ("down" if d == "B" else "up"))
        # 타고 내리기
        for v in f.vehicles:
            c, k = v.core, open_at[v.name]
            if k is not None:
                if self.served[v.name] != (k, c.dwell_start):
                    self.served[v.name] = (k, c.dwell_start)
                    rs = self.riders[v.name]
                    off = [p for p in rs if p["d"] == k]
                    for p in off:
                        p["t_alight"] = now
                    rs[:] = [p for p in rs if p["d"] != k]
                    room = CAPACITY - len(rs)
                    el = [p for p in self.waiting[k] if self.eligible(p, v)][:room]
                    for p in el:
                        p["t_board"], p["veh"] = now, v.name
                        rs.append(p)
                    self.waiting[k] = [p for p in self.waiting[k] if p not in el]
                    for d in sorted({p["d"] for p in el}):
                        if not (c.requests.get(d) or {}).get("dest"):
                            c.dest_button(d)
                    if f.mode == "same" and not self.waiting[k]:
                        for o in f.vehicles:
                            if o is not v and (o.core.requests.get(k) or {}).get("station"):
                                o.core.station_cancel(k)
                    w = len(el) * BOARD_SEC + len(off) * ALIGHT_SEC
                    if w > 0:
                        self.work[v.name] = now + w
                        c.door_open_button(held=True)
                if self.work[v.name] is not None and now >= self.work[v.name]:
                    self.work[v.name] = None
                    c.button_release()
            elif self.work[v.name] is not None:
                self.work[v.name] = None
                c.button_release()

    def done(self):
        return not self.future and not any(self.riders.values()) and not any(self.waiting.values())


def run_one(mode, demand, hours, seed, vehicle):
    pax = make_passengers(demand, hours, seed)
    f = FleetSim(mode, Params(IDLE_MODE="stay"), vehicle=vehicle, dt=0.2, seed=seed)
    pm = FleetPassengers(f, pax)
    f.hooks.append(pm)
    f.run(hours * 3600)
    f.run(3600, until=lambda f: pm.done())
    served = [p for p in pax if p["t_alight"] is not None]
    waits = [p["t_board"] - p["t_arr"] for p in served]
    rides = [p["t_alight"] - p["t_board"] for p in served]
    ev = [e for v in f.vehicles for e in v.core.log]
    return {
        "n": len(pax), "served": len(served),
        "wait_mean": st.mean(waits) if waits else 0, "wait_p90": pctl(waits, 90),
        "ride_mean": st.mean(rides) if rides else 0,
        "trip_mean": st.mean([w + r for w, r in zip(waits, rides)]) if waits else 0,
        "km": sum(v.B.odometer() for v in f.vehicles) / 1000,
        "uturn_waits": sum(1 for e in ev if e["event"] == "uturn_hold"),
        "platform_yields": sum(1 for e in ev if e["event"] == "platform_yield"),
        "watchdog": sum(1 for e in ev if e["event"].startswith("watchdog")),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--hours", type=float, default=1.0)
    ap.add_argument("--vehicle", default="sprinter")
    a = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    rows = []
    for dname, dem in DEMANDS.items():
        for mname, mode in MODES.items():
            res = [run_one(mode, dem, a.hours, s, a.vehicle) for s in range(a.seeds)]
            agg = {k: st.mean(r[k] for r in res) for k in res[0]}
            agg["served_rate"] = sum(r["served"] for r in res) / max(1, sum(r["n"] for r in res))
            rows.append({"demand": dname, "fleet": mname, **agg})
            print(f'{dname:18s} {mname:10s} 대기 {agg["wait_mean"] / 60:5.1f}분 (90% {agg["wait_p90"] / 60:5.1f}) '
                  f'탑승 {agg["ride_mean"] / 60:5.1f}분 전체 {agg["trip_mean"] / 60:5.1f}분 주행 {agg["km"]:5.1f}km '
                  f'유턴대기 {agg["uturn_waits"]:4.1f} 승강장양보 {agg["platform_yields"]:4.1f} 막힘 {agg["watchdog"]:.1f}')
    with open(os.path.join(OUT, "fleet_summary.csv"), "w", newline="", encoding="utf-8-sig") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    lines = [f"# 차 대수·방향 비교 (가짜 시뮬레이터, {a.vehicle}, {a.hours:g}시간 x seed {a.seeds})", "",
             "| 수요 | 운행 | 평균 대기 | 90% 대기 | 평균 탑승 | 대기+탑승 | 주행 km(합) | 유턴 대기 | 승강장 양보 |",
             "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f'| {r["demand"]} | {r["fleet"]} | {r["wait_mean"] / 60:.1f}분 | {r["wait_p90"] / 60:.1f}분 | '
                     f'{r["ride_mean"] / 60:.1f}분 | {r["trip_mean"] / 60:.1f}분 | {r["km"]:.1f} | '
                     f'{r["uturn_waits"]:.1f}회 | {r["platform_yields"]:.1f}회 |')
    lines += ["", "가정은 compare_policies.py 와 같음 (정원 12명, 탑승 2초/명, 하차 1.5초/명, 4.2 m/s). "
              "반대 방향은 승객이 ▲/▼ 중 빨리 도착하는 쪽을 고른다고 봄."]
    with open(os.path.join(OUT, "fleet_summary.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")
    plot(rows)


def plot(rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for name in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP", "Noto Sans KR"):
        if any(name in f.name for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = name
            break
    plt.rcParams["axes.unicode_minus"] = False
    demands, modes = list(DEMANDS), list(MODES)
    colors = ["#2a78d6", "#eb6834", "#1baf7a"]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for ax, key, title in ((axes[0], "wait_mean", "평균 대기 시간 (분)"), (axes[1], "trip_mean", "대기 + 탑승 시간 (분)")):
        w = 0.26
        for j, m in enumerate(modes):
            vals = [next(r[key] for r in rows if r["demand"] == d and r["fleet"] == m) / 60 for d in demands]
            xs = [i + (j - 1) * w for i in range(len(demands))]
            ax.bar(xs, vals, w * 0.9, color=colors[j], label=m, edgecolor="white", linewidth=1.5)
            for x, v in zip(xs, vals):
                ax.text(x, v, f"{v:.1f}", ha="center", va="bottom", fontsize=8, color="#333")
        ax.set_xticks(range(len(demands)))
        ax.set_xticklabels([d.split(" (")[0] for d in demands])
        ax.set_title(title, fontsize=11, loc="left")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", color="#e5e5e5")
        ax.set_axisbelow(True)
    axes[0].legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "fleet_compare.png"), dpi=150)


if __name__ == "__main__":
    main()
