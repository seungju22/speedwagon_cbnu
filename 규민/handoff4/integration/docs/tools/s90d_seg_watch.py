#!/usr/bin/env python3
# 11/15 세션90d: s82_seg_watch.py 사본 + --onroad-poly(주차장 판·입구 넓힌 면처럼 CARLA 차로가 없는 달릴 수 있는 면). 차 중심(지도 좌표)이 그 다각형 안이면 wheels_off 를 이탈로 안 셈(세션90c T3a 가 판 위에서 10초 만에 끊긴 것 고침)
#   다각형 파일: json {"polygons": {이름: [[x, y], ...]}} 또는 레이어 꼴 {"actors": [{foot_wkt}]}(지도 좌표). 판정은 shapely 없이 점-다각형(짝홀)
# (s82 원문) 11/11 세션82: s75_offroad_watch.py 사본 + 정지 감시. 구간 하나를 지켜보다 아래 중 하나면 <marker> 에 까닭을 쓰고 구간 스크립트(--pid)를 TERM 으로 끔
#   (1) 바퀴 이탈(wheels_off > 0)이 시뮬 --sec 초(기본 10) 넘게 이어짐(s75 와 같은 판정)
#   (2) 속도 --vstop m/s(기본 0.1) 밑이 시뮬 --stop 초(기본 30) 넘게 이어지고, 그 자리가 구간 목표에서 --goal-r m(기본 5) 밖
#       회차에 장면 없음(움직이는 물체 없음)이라 이런 정지는 인지 객체 탓일 가능성이 큼. 거짓 객체였는지는 회차 뒤 객체 bag 으로 가름
# 바꾼 것: track csv 머리줄이 쓰일 때까지 기다림(s75 는 1구간에서 머리줄 전에 떠서 죽음, s80 보고서 5절)
# 사용: python3 s82_seg_watch.py <track.csv> <marker> --pid <PID> --goal <x,y 지도 좌표> [--sec 10] [--stop 30]
import argparse, math, os, signal, time

ap = argparse.ArgumentParser(); ap.add_argument("csv"); ap.add_argument("marker"); ap.add_argument("--pid", type=int, required=True)
ap.add_argument("--goal", required=True); ap.add_argument("--sec", type=float, default=10.0); ap.add_argument("--stop", type=float, default=30.0)
ap.add_argument("--vstop", type=float, default=0.1); ap.add_argument("--goal-r", type=float, default=5.0); ap.add_argument("--onroad-poly", default="")
a = ap.parse_args()
gx, gy = map(float, a.goal.split(","))
POLYS = []
if a.onroad_poly:
    import json, re as _re
    d = json.load(open(a.onroad_poly))
    if "polygons" in d: POLYS = [p for p in d["polygons"].values()]
    for act in d.get("actors", []):
        nums = [float(v) for v in _re.findall(r"-?\d+\.?\d*", act["foot_wkt"])]; POLYS.append(list(zip(nums[0::2], nums[1::2])))
    print(time.strftime("%T"), "watch: onroad polygons", len(POLYS), flush=True)
def inside(px, py):
    for P in POLYS:
        c = False; n = len(P)
        for i in range(n):
            (x1, y1), (x2, y2) = P[i], P[(i + 1) % n]
            if (y1 > py) != (y2 > py) and px < (x2 - x1) * (py - y1) / (y2 - y1 + 1e-12) + x1: c = not c
        if c: return True
    return False
n_onroad = 0
hdr = None
for _ in range(240):
    if os.path.exists(a.csv):
        with open(a.csv) as f0:
            h = f0.readline()
        if h.endswith("\n"): hdr = h.strip().split(","); break
    time.sleep(1)
if hdr is None: print(time.strftime("%T"), "watch: track 머리줄 없음, 감시 안 함", flush=True); raise SystemExit(0)
f = open(a.csv); f.seek(0, 2)   # 지금 끝부터(앞 구간은 안 봄)
iw, isim, ix, iy, iv = hdr.index("wheels_off"), hdr.index("sim"), hdr.index("x"), hdr.index("y"), hdr.index("v")
t_off = None; t_stop = None; moved = False; buf = ""   # 이 구간에서 아직 안 움직였으면 정지 한도에 60초 더함(출발 전 경로·자율 전환 대기)


def cut(msg):
    open(a.marker, "w").write(msg + "\n"); print(time.strftime("%T"), msg, flush=True)
    try: os.kill(a.pid, signal.SIGTERM)
    except OSError: pass


while True:
    try: os.kill(a.pid, 0)
    except OSError: break
    line = f.readline()
    if not line: time.sleep(0.2); continue
    buf += line
    if not buf.endswith("\n"): continue
    r = buf.strip().split(","); buf = ""
    if len(r) < len(hdr): continue
    sim, wo, x, y, v = float(r[isim]), int(r[iw]), float(r[ix]), float(r[iy]), float(r[iv])
    if wo > 0 and POLYS and inside(x, -y):   # track 은 CARLA 좌표(지도 y = -y)
        n_onroad += 1; wo = 0
        if n_onroad % 200 == 1: print(time.strftime("%T"), f"watch: on onroad-poly at {x:.1f},{-y:.1f} sim {sim:.1f} (n {n_onroad})", flush=True)
    if wo > 0:
        if t_off is None: t_off = sim
        if sim - t_off >= a.sec:
            cut(f"cut offroad {sim - t_off:.1f}s wheels {wo} at {x:.1f},{y:.1f} sim {sim:.1f}"); break
    else:
        t_off = None
    if abs(v) > 0.5: moved = True
    far = math.hypot(x - gx, -y - gy) > a.goal_r   # track 은 CARLA 좌표(지도 y = -y)
    lim = a.stop if moved else a.stop + 60   # 한 번도 안 움직였으면(출발 대기 포함) 60초 더 줌
    if abs(v) < a.vstop and far:
        if t_stop is None: t_stop = sim
        if sim - t_stop >= lim:
            cut(f"cut stop {sim - t_stop:.1f}s at {x:.1f},{y:.1f} (map {x:.1f},{-y:.1f}) sim {sim:.1f}"); break
    else:
        t_stop = None
