#!/usr/bin/env python3
# 11/13 2단계: 중앙선·차선 디버그 선 그리기(CARLA debug.draw_line). 도로 도색이 아니라 지도(Lanelet2 v3.3g) 경계를 디버그 선으로 그린 것
#   선 자료: map/data/center_lines/center_lines_v33g.json(map/scripts/s85_center_lines.py). 노란 겹선·흰 점선(3m 칠 5m 띔)·흰 실선
#   디버그 선은 유지 시간(life_time, 시뮬 초)이 지나면 사라져서, 시뮬 시간으로 --period 초마다 유지 --period+2 초로 다시 그림
#   켜고 끄기: --lines on|off. off 면 아무것도 안 그리고 끝남(이미 그린 선은 유지 시간 뒤 사라짐). 이 프로세스를 PID 로 끄면 다시 그리기가 멈춤
#   --once: 한 번만 그리고 끝(화면 한 장 찍을 때). 다른 클라이언트가 동기 모드로 틱을 돌리는 동안 wait_for_tick 으로 따라감
#   높이: 도로면 위 --z m(기본 0.03). 굵기 0.12m. 점 열은 --simplify m(기본 0.05) 오차로 줄여 조각 수를 줄임(처음 판 19,862조각에서 배율 12.3 -> 3.0)
# 사용: .venv-carla/bin/python integration/docs/tools/s85_draw_lines.py [--lines on] [--period 10] [--once] [--kinds yellow_double,white_dashed,white_solid] [--near x,y,r]
import argparse, json, math, sys, time
from pathlib import Path
import carla

C = Path.home() / "campus_mobility_sim"
ap = argparse.ArgumentParser()
ap.add_argument("--lines", default="on", choices=["on", "off"]); ap.add_argument("--period", type=float, default=10.0); ap.add_argument("--once", action="store_true")
ap.add_argument("--kinds", default="yellow_double,white_dashed,white_solid"); ap.add_argument("--z", type=float, default=0.03)
ap.add_argument("--near", default=None, help="x,y,r: 지도 좌표 이 원 안 선만(시험용)"); ap.add_argument("--data", default=str(C / "map/data/center_lines/center_lines_v33g.json"))
ap.add_argument("--simplify", type=float, default=0.05, help="선 점 열 줄이기 허용 오차(m). 0 이면 그대로")
ap.add_argument("--host", default="localhost"); ap.add_argument("--port", type=int, default=2000)
a = ap.parse_args()
if a.lines == "off":
    print("lines off: 그리지 않음"); sys.exit(0)
D = json.loads(Path(a.data).read_text()); KIND = set(a.kinds.split(","))
COL = dict(yellow_double=carla.Color(255, 200, 0), white_dashed=carla.Color(255, 255, 255), white_solid=carla.Color(255, 255, 255))
near = tuple(float(v) for v in a.near.split(",")) if a.near else None


def segs():
    """(시작, 끝, 색) 목록. 지도 좌표 -> CARLA (x, -y)"""
    out = []
    for ln in D["lines"]:
        k = ln["kind"]
        if k not in KIND: continue
        P = ln["pts"]
        if a.simplify > 0 and len(P) > 2:
            from shapely.geometry import LineString as _LS
            P = [list(q) for q in _LS(P).simplify(a.simplify).coords]
        if near and min(math.dist(p, near[:2]) for p in P) > near[2]: continue
        if k == "yellow_double":
            for off in (-0.12, 0.12):   # 겹선: 선 양옆 0.12m 에 두 줄
                Q = []
                for i, p in enumerate(P):
                    a_, b_ = P[max(0, i - 1)], P[min(len(P) - 1, i + 1)]; h = math.atan2(b_[1] - a_[1], b_[0] - a_[0])
                    Q.append((p[0] - off * math.sin(h), p[1] + off * math.cos(h)))
                out += [(u, v, COL[k]) for u, v in zip(Q, Q[1:])]
        elif k == "white_dashed":   # 3m 칠 5m 띔
            acc = 0.0
            for u, v in zip(P, P[1:]):
                L = math.dist(u, v); s = 0.0
                while s < L:
                    ph = (acc + s) % 8.0; step = min(L - s, (3.0 - ph) if ph < 3.0 else (8.0 - ph))
                    if ph < 3.0:
                        f0, f1 = s / L, (s + step) / L
                        out.append(((u[0] + (v[0] - u[0]) * f0, u[1] + (v[1] - u[1]) * f0), (u[0] + (v[0] - u[0]) * f1, u[1] + (v[1] - u[1]) * f1), COL[k]))
                    s += max(step, 1e-3)
                acc += L
        else:
            out += [(u, v, COL[k]) for u, v in zip(P, P[1:])]
    return out


S = segs()
cl = carla.Client(a.host, a.port); cl.set_timeout(30); W = cl.get_world(); dbg = W.debug


def draw(life):
    t0 = time.time()
    for u, v, c in S:
        dbg.draw_line(carla.Location(u[0], -u[1], a.z), carla.Location(v[0], -v[1], a.z), thickness=0.12, color=c, life_time=life)
    return time.time() - t0


print(f"lines on: 조각 {len(S)}개, 종류 {sorted(KIND)}, 주기 {a.period}s(시뮬)", flush=True)
if a.once:
    # 그리기는 비동기 RPC 라 바로 끝내면 뒤쪽 선이 안 보내짐(11/13 처음 판: 4차로 화면에 점선 하나만). 동기 호출 하나로 다 보낸 뒤 끝냄
    ds = draw(a.period + 2.0); time.sleep(1.0); W.get_settings(); print("draw_s", round(ds, 2), flush=True); sys.exit(0)
last = -1e9
while True:
    snap = W.wait_for_tick(seconds=60.0)
    t = snap.timestamp.elapsed_seconds
    if t - last >= a.period:
        ds = draw(a.period + 2.0); last = t
        print(f"{time.strftime('%T')} sim {t:.1f} redraw {len(S)} {ds:.2f}s", flush=True)
