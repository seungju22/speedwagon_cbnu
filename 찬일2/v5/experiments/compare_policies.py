#!/usr/bin/env python3
"""운행 방식 비교 실험 (가짜 시뮬레이터, 셔틀 판단 로직은 실제 노드와 같은 코드).

승객이 정해진 수요로 정류장에 나타나 호출 버튼을 누르고, 셔틀이 오면 타서 도착지 버튼을 누르고, 도착하면 내린다.
운행 방식마다 같은 승객 목록(같은 seed)으로 돌려서 대기 시간·탑승 시간·주행 거리를 비교한다.

    python3 experiments/compare_policies.py                # 기본: 수요 3가지 x 방식 3가지 x seed 5
    python3 experiments/compare_policies.py --seeds 10 --hours 2

결과: experiments/results/summary.csv, passengers.csv, summary.md, compare.png
가정(정해진 값이 아님, 판단해서 바꿀 것): DEMANDS 의 시간당 승객 수와 출발·도착 비율, 정원 12명,
탑승 2초/명, 하차 1.5초/명, 평균 주행 4.2 m/s(15 km/h), 출발 지연 2초.
"""
import argparse
import csv
import os
import random
import statistics as st
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from shuttle.core import Params            # noqa: E402
from shuttle.sim import Sim                # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")

# 정류장: 1 정문, 2 양성재, 3 후문, 4 도서관남문, 5 도서관북문, 6 개성재
DEMANDS = {
    "아침 등교 (시간당 90명)": {
        "rate_per_h": 90,
        "origin": {"1": 0.30, "2": 0.30, "6": 0.30, "3": 0.05, "4": 0.025, "5": 0.025},
        "dest": {"4": 0.30, "5": 0.30, "3": 0.20, "1": 0.10, "2": 0.05, "6": 0.05},
    },
    "평시 (시간당 30명)": {"rate_per_h": 30, "origin": None, "dest": None},
    "한산 (시간당 6명)": {"rate_per_h": 6, "origin": None, "dest": None},
}
POLICIES = {
    "호출 운행 · 개성재 대기": dict(OPERATION="demand", IDLE_MODE="home", IDLE_HOME="6"),
    "호출 운행 · 제자리 대기": dict(OPERATION="demand", IDLE_MODE="stay"),
    "계속 순환": dict(OPERATION="circulate", IDLE_MODE="stay"),
}
CAPACITY = 12
BOARD_SEC, ALIGHT_SEC = 2.0, 1.5
KEYS = ["1", "2", "3", "4", "5", "6"]


def pick(rng, weights, exclude=None):
    w = weights or {k: 1.0 for k in KEYS}
    items = [(k, v) for k, v in w.items() if k != exclude]
    r = rng.random() * sum(v for _, v in items)
    for k, v in items:
        r -= v
        if r <= 0:
            return k
    return items[-1][0]


def make_passengers(demand, hours, seed):
    rng = random.Random(seed)
    t, out = 0.0, []
    rate = demand["rate_per_h"] / 3600.0
    while True:
        t += rng.expovariate(rate)
        if t > hours * 3600:
            return out
        o = pick(rng, demand["origin"])
        d = pick(rng, demand["dest"], exclude=o)
        out.append({"id": len(out), "o": o, "d": d, "t_arr": t, "t_board": None, "t_alight": None})


class PassengerModel:
    def __init__(self, pax):
        self.future = sorted(pax, key=lambda p: p["t_arr"])
        self.all = pax
        self.waiting = {k: [] for k in KEYS}
        self.riders = []
        self.work_until = None
        self.served_dwell = None      # 이번 정차에서 이미 처리한 정류장
        self.empty_m = 0.0
        self.last_odo = 0.0

    def __call__(self, sim):
        c, now = sim.core, sim.clock.now()
        odo = sim.B.odometer()
        if not self.riders:
            self.empty_m += odo - self.last_odo
        self.last_odo = odo
        while self.future and self.future[0]["t_arr"] <= now:
            p = self.future.pop(0)
            self.waiting[p["o"]].append(p)
        dwelling = c.state == "DWELL" and c.door_open
        # 기다리는 사람은 호출 버튼이 꺼져 있으면 누른다 (셔틀이 지금 여기 문 열고 있으면 안 누름)
        for k, q in self.waiting.items():
            if q and not (dwelling and c.dwell_key == k):
                r = c.requests.get(k)
                if not (r and r["station"]):
                    c.station_button(k)
        if dwelling:
            k = c.dwell_key
            if self.served_dwell != (k, c.dwell_start):
                self.served_dwell = (k, c.dwell_start)
                off = [p for p in self.riders if p["d"] == k]
                for p in off:
                    p["t_alight"] = now
                self.riders = [p for p in self.riders if p["d"] != k]
                room = CAPACITY - len(self.riders)
                on, self.waiting[k] = self.waiting[k][:room], self.waiting[k][room:]
                for p in on:
                    p["t_board"] = now
                    self.riders.append(p)
                for d in sorted({p["d"] for p in on}):
                    r = c.requests.get(d)
                    if not (r and r["dest"]):
                        c.dest_button(d)
                work = len(on) * BOARD_SEC + len(off) * ALIGHT_SEC
                if work > 0:
                    self.work_until = now + work
                    c.door_open_button(held=True)
            if self.work_until is not None and now >= self.work_until:
                self.work_until = None
                c.button_release()
        elif self.work_until is not None:
            self.work_until = None
            c.button_release()

    def done(self):
        return not self.future and not self.riders and not any(self.waiting.values())


def run_one(policy_kw, demand, hours, seed, vehicle):
    pax = make_passengers(demand, hours, seed)
    sim = Sim(Params(**policy_kw), vehicle=vehicle, seed=seed, dt=0.2)
    pm = PassengerModel(pax)
    sim.hooks.append(pm)
    sim.run(hours * 3600)
    sim.run(3600, until=lambda s: pm.done())       # 남은 승객 다 내려 줄 때까지 (최대 1시간 더)
    served = [p for p in pax if p["t_alight"] is not None]
    waits = [p["t_board"] - p["t_arr"] for p in served]
    rides = [p["t_alight"] - p["t_board"] for p in served]
    stops = [e for e in sim.core.log if e["event"] == "arrive" and e["door"]]
    return {
        "n": len(pax), "served": len(served),
        "wait_mean": st.mean(waits) if waits else 0, "wait_p90": pctl(waits, 90),
        "ride_mean": st.mean(rides) if rides else 0, "trip_mean": st.mean([w + r for w, r in zip(waits, rides)]) if waits else 0,
        "km": sim.B.odometer() / 1000, "empty_km": pm.empty_m / 1000, "door_stops": len(stops),
        "watchdog": sum(1 for e in sim.core.log if e["event"].startswith("watchdog")),
    }, pax


def pctl(xs, q):
    if not xs:
        return 0
    xs = sorted(xs)
    i = min(len(xs) - 1, max(0, round(q / 100 * (len(xs) - 1))))
    return xs[i]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--hours", type=float, default=1.0)
    ap.add_argument("--vehicle", default="sprinter")
    args = ap.parse_args()
    os.makedirs(OUT, exist_ok=True)
    rows, pax_rows = [], []
    for dname, dem in DEMANDS.items():
        for pname, pkw in POLICIES.items():
            res = []
            for seed in range(args.seeds):
                r, pax = run_one(pkw, dem, args.hours, seed, args.vehicle)
                res.append(r)
                for p in pax:
                    pax_rows.append({"demand": dname, "policy": pname, "seed": seed, **p})
            agg = {k: st.mean(r[k] for r in res) for k in res[0]}
            agg["served_rate"] = sum(r["served"] for r in res) / max(1, sum(r["n"] for r in res))
            rows.append({"demand": dname, "policy": pname, **agg})
            print(f'{dname:18s} {pname:16s} 대기 {agg["wait_mean"] / 60:5.1f}분 (90% {agg["wait_p90"] / 60:5.1f}) '
                  f'탑승 {agg["ride_mean"] / 60:5.1f}분  주행 {agg["km"]:5.1f}km (빈차 {agg["empty_km"]:4.1f})  '
                  f'처리 {agg["served_rate"] * 100:5.1f}%')
    with open(os.path.join(OUT, "summary.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    with open(os.path.join(OUT, "passengers.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=list(pax_rows[0]))
        w.writeheader()
        w.writerows(pax_rows)
    write_md(rows, args)
    try:
        plot(rows)
    except Exception as e:
        print(f'그림 건너뜀: {e}')


def write_md(rows, args):
    lines = [f"# 운행 방식 비교 (가짜 시뮬레이터, {args.vehicle} 노선, {args.hours:g}시간 x seed {args.seeds})", "",
             "| 수요 | 운행 방식 | 평균 대기 | 90% 대기 | 평균 탑승 | 주행 km | 빈차 km | 문 연 정차 |",
             "|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f'| {r["demand"]} | {r["policy"]} | {r["wait_mean"] / 60:.1f}분 | {r["wait_p90"] / 60:.1f}분 | '
                     f'{r["ride_mean"] / 60:.1f}분 | {r["km"]:.1f} | {r["empty_km"]:.1f} | {r["door_stops"]:.0f} |')
    lines += ["", "가정: 시간당 승객 수와 출발·도착 비율(compare_policies.py DEMANDS), 정원 12명, 탑승 2초/명, "
              "하차 1.5초/명, 평균 4.2 m/s. 차 1대. 실제 수요 자료가 생기면 DEMANDS 만 바꿔 다시 돌리면 됨."]
    with open(os.path.join(OUT, "summary.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def plot(rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for name in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans CJK JP", "Noto Sans KR", "UnDotum"):
        if any(name in f.name for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = name
            break
    plt.rcParams["axes.unicode_minus"] = False
    demands = list(DEMANDS)
    policies = list(POLICIES)
    colors = ["#2a78d6", "#eb6834", "#1baf7a"]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    for ax, key, title, unit in ((axes[0], "wait_mean", "평균 대기 시간", 60), (axes[1], "km", "1시간 주행 거리", 1)):
        w = 0.26
        for j, p in enumerate(policies):
            vals = [next(r[key] for r in rows if r["demand"] == d and r["policy"] == p) / unit for d in demands]
            xs = [i + (j - 1) * w for i in range(len(demands))]
            ax.bar(xs, vals, w * 0.9, color=colors[j], label=p, edgecolor="white", linewidth=1.5)
            for x, v in zip(xs, vals):
                ax.text(x, v, f"{v:.1f}", ha="center", va="bottom", fontsize=8, color="#333")
        ax.set_xticks(range(len(demands)))
        ax.set_xticklabels([d.split(" (")[0] for d in demands])
        ax.set_title(title + (" (분)" if unit == 60 else " (km)"), fontsize=11, loc="left")
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", color="#e5e5e5")
        ax.set_axisbelow(True)
    axes[0].legend(frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "compare.png"), dpi=150)


if __name__ == "__main__":
    main()
