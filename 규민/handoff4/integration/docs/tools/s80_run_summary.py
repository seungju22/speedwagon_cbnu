#!/usr/bin/env python3
"""11/09: 순환 회차 자동 요약(서버 없이). s76_loop_eval.py(도착·시간·정지 오차·옆 벗어남·가감속) + s75_wheel_recheck.py(바퀴 이탈 다시 가름)를
구간마다 묶고, 감속 사건·실시간 배율·자세(z·롤·피치)·쓴 파일 판과 해시를 더함.
- 바퀴 이탈: track 의 wheels_off(주행 중 판정, get_waypoint Driving|Sidewalk 가 None) 틱 중 '틈'(0.2m 맞은편 두 점이 둘 다 면)을 뺀 '진짜' 틱.
  틱·초(틱 x 0.05)·이어진 최대 초·자리(10m 칸으로 묶은 지도 좌표, 그 칸 틱 수, road)
- 감속: v 를 0.25s(5틱) 앞뒤 차분(s76 과 같음). -3 m/s2(가정 기준)보다 센 틱이 이어진 덩어리를 한 번으로 셈. 목표 3m 안이면 '정차 끝'으로 표시
- 실시간 배율: 구간 시뮬 시간 / 벽시계 시간
- 인지 처리 시간: 이 회차에 top 기록(logs/s67/top_<tag>.txt)이 있으면 그 줄 수만 적음(값은 별도 도구). 없으면 '기록 없음'
사용: .venv-carla/bin/python s80_run_summary.py <tag> <segments.txt> <out.json> [--file 이름=경로 ...]
"""
import argparse, csv, hashlib, json, math, re, sys
from datetime import datetime
from pathlib import Path

C = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(C / "map/scripts"))
import s72_common as K, carla

ap = argparse.ArgumentParser(); ap.add_argument("tag"); ap.add_argument("segs"); ap.add_argument("out")
ap.add_argument("--logdir", default=str(C / "integration/logs")); ap.add_argument("--file", action="append", default=[])
ap.add_argument("--dec", type=float, default=-3.0)
a = ap.parse_args()
L = Path(a.logdir); log = (L / f"i5_run_{a.tag}.log").read_text().splitlines()
segs = [l.split() for l in Path(a.segs).read_text().splitlines() if l.strip() and not l.startswith("#")]
T = list(csv.DictReader(open(L / f"i5_track_{a.tag}.csv")))
for r in T:
    for k in ("wall", "sim", "x", "y", "yaw", "v", "lat", "z", "pitch", "roll"): r[k] = float(r[k])
wl = json.loads(re.search(r"wheels_local (\[.*\])", (L / f"i5_track_{a.tag}.log").read_text()).group(1))
M = K.cmap(); RD = carla.LaneType.Driving | carla.LaneType.Sidewalk; cache = {}


def on0(x, y):   # CARLA 좌표
    k = (round(x * 20), round(y * 20))
    if k not in cache: cache[k] = M.get_waypoint(carla.Location(k[0] / 20, k[1] / 20, 0), project_to_road=False, lane_type=RD) is not None
    return cache[k]


def gap(x, y):
    d = 0.2
    return any(on0(x + dx, y + dy) and on0(x - dx, y - dy) for dx, dy in ((d, 0), (0, d), (d, d), (d, -d)))


cut = (L / f"i5_run_{a.tag}.cut").read_text().strip() if (L / f"i5_run_{a.tag}.cut").exists() else ""
day = datetime.fromtimestamp(T[0]["wall"]).strftime("%Y-%m-%d")
wall = lambda hms: datetime.strptime(f"{day} {hms}", "%Y-%m-%d %H:%M:%S").timestamp()
WN = ["앞 왼", "앞 오른", "뒤 왼", "뒤 오른"]   # wheels_local 순서(CARLA 차 좌표, +y 가 오른쪽)
res = dict(tag=a.tag, cut=cut, dec_threshold=a.dec, segs=[], files={})
for f in a.file:
    n, p = f.split("=", 1); pp = Path(p)
    res["files"][n] = dict(path=p, sha256_16=hashlib.sha256(pp.read_bytes()).hexdigest()[:16] if pp.is_file() else "없음")
for ln in log:   # 회차 로그의 차·지도 줄
    if " vehicle " in ln or " map [" in ln or "speed_bump" in ln: res.setdefault("run_log_lines", []).append(ln[9:])
for sg in segs:
    name, gx, gy, qz, qw = sg[0], float(sg[1]), float(sg[2]), float(sg[3]), float(sg[4]); exp = float(sg[10]) if len(sg) > 10 else None
    gyaw = 2 * math.atan2(qz, qw)
    st = next((l for l in log if f"seg {name} start" in l), None); en = next((l for l in log if f"seg {name} end" in l), None)
    d = dict(seg=name, expect_s=exp, started=st is not None, waypoint=sg[5] if len(sg) > 5 and sg[5] != "-" else None)
    if st is None: res["segs"].append(d); continue
    t0 = wall(st.split()[0]); t1 = wall(en.split()[0]) if en else T[-1]["wall"]
    if en:
        m = re.search(r"elapsed_s (\d+) state (\d+) pose x: ([-\d.e]+) y: ([-\d.e]+)", en)
        el, state, px, py = int(m.group(1)), int(m.group(2)), float(m.group(3)), float(m.group(4))
        dx, dy = px - gx, py - gy
        d.update(elapsed_s=el, ratio_to_expect=round(el / exp, 2) if exp else None, state=state, arrived=state == 3,
                 stop_along_m=round(dx * math.cos(gyaw) + dy * math.sin(gyaw), 3), stop_lat_m=round(-dx * math.sin(gyaw) + dy * math.cos(gyaw), 3))
    else:
        d.update(arrived=False, note="end 줄 없음(끊김)")
    rs = [r for r in T if t0 <= r["wall"] <= t1]
    if not rs: res["segs"].append(d); continue
    mv = [r for r in rs if r["v"] > 0.3]; lat = sorted(abs(r["lat"]) for r in mv)
    # 바퀴 이탈 다시 가름
    real_ticks, gap_ticks, run, mxrun, cells = 0, 0, 0, 0, {}
    for r in rs:
        if int(r["wheels_off"]) == 0: run = 0; continue
        yaw = math.radians(r["yaw"]); c, s = math.cos(yaw), math.sin(yaw)
        real = [i for i, (p, q, _) in enumerate(wl) if not on0(r["x"] + p * c - q * s, r["y"] + p * s + q * c) and not gap(r["x"] + p * c - q * s, r["y"] + p * s + q * c)]
        if real:
            real_ticks += 1; run += 1; mxrun = max(mxrun, run)
            k = (int(r["x"] // 10) * 10, int(-r["y"] // 10) * 10)
            cl = cells.setdefault(k, dict(x=k[0] + 5, y=k[1] + 5, ticks=0, roads=set(), wheels=set())); cl["ticks"] += 1; cl["roads"].add(r["road"])
            cl["wheels"].update(WN[i] if len(wl) == 4 else str(i) for i in real)
        else:
            gap_ticks += 1; run = 0
    places = sorted(cells.values(), key=lambda c: -c["ticks"])
    for c in places: c["roads"] = sorted(c["roads"]); c["wheels"] = sorted(c["wheels"])
    # 가감속
    acc = []
    for i in range(5, len(rs) - 5):
        dt = rs[i + 5]["sim"] - rs[i - 5]["sim"]
        if 0.4 < dt < 0.6: acc.append(((rs[i + 5]["v"] - rs[i - 5]["v"]) / dt, rs[i]))
    hi = [x for x, r in acc if r["v"] >= 0.5]
    ev, cur = [], None
    for x, r in acc:
        if x < a.dec:
            low = math.hypot(r["x"] - gx, -r["y"] - gy) < 3.0   # 목표 3m 안 = 정차 끝
            if cur is None: cur = dict(sim0=r["sim"], min=x, x=r["x"], y=-r["y"], v=r["v"], low=low)
            elif x < cur["min"]: cur.update(min=x, x=r["x"], y=-r["y"], v=r["v"], low=low)
        elif cur is not None:
            ev.append(cur); cur = None
    if cur: ev.append(cur)
    ev = [dict(sim=round(e["sim0"] - rs[0]["sim"], 1), dec=round(e["min"], 2), x=round(e["x"], 1), y=round(e["y"], 1), v=round(e["v"], 2),
               where="정차 끝(목표 3m 안)" if e["low"] else "주행 중") for e in ev]
    sim_span = rs[-1]["sim"] - rs[0]["sim"]; wall_span = rs[-1]["wall"] - rs[0]["wall"]
    d.update(ticks=len(rs), v_max=round(max(r["v"] for r in rs), 2),
             lat_max=round(lat[-1], 3) if lat else None, lat_p95=round(lat[int(0.95 * (len(lat) - 1))], 3) if lat else None,
             hits=max(int(r["hits"]) for r in rs), offroad_ticks=sum(int(r["offroad"]) for r in rs),
             wheels_off_ticks_raw=sum(int(r["wheels_off"]) > 0 for r in rs), wheels_real_ticks=real_ticks, wheels_real_s=round(real_ticks * 0.05, 2),
             wheels_gap_ticks=gap_ticks, wheels_real_max_run_s=round(mxrun * 0.05, 2), wheels_real_places=places[:8],
             acc_max=round(max(hi), 2) if hi else None, dec_max=round(min(x for x, r in acc), 2) if acc else None,
             dec_max_moving=round(min(hi), 2) if hi else None, dec_events=len(ev), dec_events_moving=sum(e["where"] == "주행 중" for e in ev), dec_event_list=ev,
             realtime=round(sim_span / wall_span, 3) if wall_span > 0 else None,
             z_min=round(min(r["z"] for r in rs), 3), z_max=round(max(r["z"] for r in rs), 3),
             roll_absmax=round(max(abs(r["roll"]) for r in rs), 2), pitch_absmax=round(max(abs(r["pitch"]) for r in rs), 2))
    res["segs"].append(d)
top = L / f"s67/top_{a.tag}.txt"
res["perception_time"] = f"top 기록 있음 {top}" if top.exists() else "기록 없음(이 회차는 정답 객체 car 모드, 인지 처리 시간 안 잼)"
ok = [s for s in res["segs"] if s.get("arrived")]
res["summary"] = dict(arrived=f"{len(ok)}/{len(segs)}", total_s=sum(s.get("elapsed_s", 0) for s in res["segs"]),
                      hits=max([s.get("hits", 0) for s in res["segs"]] + [0]),
                      wheels_real_ticks=sum(s.get("wheels_real_ticks", 0) for s in res["segs"]),
                      wheels_real_max_run_s=max([s.get("wheels_real_max_run_s", 0) for s in res["segs"]] + [0]),
                      stop_along_abs_max=max([abs(s["stop_along_m"]) for s in ok] + [0]),
                      dec_max=min([s.get("dec_max") or 0 for s in res["segs"]]), dec_events=sum(s.get("dec_events", 0) for s in res["segs"]),
                      dec_events_moving=sum(s.get("dec_events_moving", 0) for s in res["segs"]),
                      realtime_min=min([s.get("realtime") or 9 for s in res["segs"]]), roll_absmax=max([s.get("roll_absmax", 0) for s in res["segs"]]),
                      pitch_absmax=max([s.get("pitch_absmax", 0) for s in res["segs"]]))
Path(a.out).write_text(json.dumps(res, ensure_ascii=False, indent=1))
print(json.dumps(res["summary"], ensure_ascii=False))
for s in res["segs"]:
    print(s["seg"][:24], "도착" if s.get("arrived") else "못감", s.get("elapsed_s"), "/", s.get("expect_s"), "정지", s.get("stop_along_m"),
          "바퀴", s.get("wheels_real_ticks"), f"{s.get('wheels_real_s')}s", "감속", s.get("dec_max"), s.get("dec_events"), "배율", s.get("realtime"),
          "롤", s.get("roll_absmax"), "피치", s.get("pitch_absmax"))
