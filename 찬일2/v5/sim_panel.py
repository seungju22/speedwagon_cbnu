#!/usr/bin/env python3
"""CARLA·Autoware 없이 셔틀을 돌려 보는 가짜 시뮬레이터 + 같은 버튼 패널.

    python3 sim_panel.py                      # 브라우저로 http://localhost:8765
    python3 sim_panel.py --vehicle sprinter --speed 10
    python3 sim_panel.py --operation circulate
    python3 sim_panel.py --fleet opposite         # 2대 반대 방향: A 패널 :8765, B 패널 :8766
    python3 sim_panel.py --fleet same             # 2대 같은 방향 (호출은 가까운 차가 받음)

패널 오른쪽 "가짜 시뮬레이터" 칸에서 속도(x1~x60)와 고장(맞은편 차, 앞 막힘, 자율주행 풀림 등)을 넣을 수 있다.
ROS 가 없어도 되고 파이썬 3 + PyYAML 만 있으면 된다.
"""
import math
import argparse
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from shuttle.core import Params            # noqa: E402
from shuttle.panel import start_panel_server, terminal_loop   # noqa: E402
from shuttle.sim import Sim                # noqa: E402
from shuttle.fleet import FleetSim         # noqa: E402


class Locked:
    """패널(HTTP 스레드)과 시뮬레이션 스레드가 core 를 같이 만지지 않게 감싼다"""

    def __init__(self, core, lock):
        self._c, self._l = core, lock

    def __getattr__(self, name):
        attr = getattr(self._c, name)
        if not callable(attr):
            return attr

        def wrapped(*a, **kw):
            with self._l:
                return attr(*a, **kw)
        return wrapped


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--vehicle', default='sprinter', choices=['prius', 'sprinter'], help='prius 는 SHUTTLE_MAP=v33d 일 때만')
    ap.add_argument('--operation', default='demand', choices=['demand', 'circulate'])
    ap.add_argument('--speed', type=float, default=5.0, help='시뮬레이션 배속')
    ap.add_argument('--port', type=int, default=8765)
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--dwell', type=float, default=5.0)
    ap.add_argument('--fleet', choices=['opposite', 'same'], help='2대 운행')
    ap.add_argument('--control', action='store_true', help='성주 안전 감시(통합판)도 같이 돌림')
    args = ap.parse_args()
    if args.fleet:
        return main_fleet(args)

    sim = Sim(Params(OPERATION=args.operation, DWELL_SEC=args.dwell), vehicle=args.vehicle, quiet=False,
              control=args.control)
    lock = threading.RLock()
    speed = {"x": args.speed}
    core = Locked(sim.core, lock)
    sim_cmd = make_sim_cmd(sim, sim.core, sim.B, lock, speed)
    start_panel_server(core, args.host, args.port, extra={"/api/sim": sim_cmd})
    threading.Thread(target=terminal_loop, args=(core,), daemon=True).start()
    print(f'패널: http://localhost:{args.port}  (Ctrl+C 로 끝)')
    loop(sim, lock, speed)


def loop(sim, lock, speed):
    try:
        while True:
            t0 = time.time()
            with lock:
                sim.step()
            time.sleep(max(0.0, sim.dt / speed["x"] - (time.time() - t0)))
    except KeyboardInterrupt:
        pass


class FleetCore(Locked):
    """2대 운행 패널: 정류장 호출은 배차(fleet.call)를 거침. 나머지 버튼은 이 차에"""

    def __init__(self, fleet, v, lock):
        super().__init__(v.core, lock)
        self._f, self._v = fleet, v

    def command(self, cmd, stop=None):
        if cmd == "call":
            if str(stop) not in self._v.R.locations:
                return False
            with self._l:
                self._f.call(str(stop), None if self._f.mode == "same" else self._v.direction)
            return True
        with self._l:
            return self._c.command(cmd, stop)

    def snapshot(self, since=0):
        with self._l:
            s = self._c.snapshot(since)
        s["route_id"] = f'셔틀 {self._v.name} · {s["route_id"]}'
        return s


def main_fleet(args):
    f = FleetSim(args.fleet, Params(OPERATION=args.operation, DWELL_SEC=args.dwell, IDLE_MODE="stay"),
                 vehicle=args.vehicle, quiet=False)
    lock = threading.RLock()
    speed = {"x": args.speed}
    for i, v in enumerate(f.vehicles):
        start_panel_server(FleetCore(f, v, lock), args.host, args.port + i,
                           extra={"/api/sim": make_sim_cmd(f, v.core, v.B, lock, speed)})
        print(f'셔틀 {v.name} ({"정방향" if v.direction == "up" else "반대 방향"}) 패널: http://localhost:{args.port + i}')
    loop(f, lock, speed)


FRONT_M = 4.676      # 스프린터 뒷바퀴 축 -> 앞 범퍼 (축거 3.661 + 앞 오버행 1.015)


def make_sim_cmd(sim, core, B, lock, speed):
    def sim_cmd(body):
        a, arg = body.get("action"), body.get("arg")
        with lock:
            t = sim.clock.now()
            R = core.R
            if a == "speed":
                speed["x"] = max(0.1, float(body.get("value", 1)))
                core.info(f'[가짜] 배속 x{speed["x"]:g}')
            elif a == "oncoming":
                u = next((u for u in R.uturns if u["name"] == arg), None)
                if u is None:
                    return {"ok": False}
                B.scripted_objects.append({"x": u["mid"][0], "y": u["mid"][1], "speed": 3.0, "cls": "car",
                                           "t0": t, "t1": t + 20})
                core.info(f'[가짜] {arg} 유턴 자리에 맞은편 차 20초')
            elif a == "block":
                B.stuck_windows.append((t, t + 60))
                core.info('[가짜] 앞이 60초 막힘')
            elif a == "disengage":
                B.disengage_at.append(t)
                core.info('[가짜] 자율주행 풀림')
            elif a == "route_lost":
                B.route_lost_at.append(t)
                core.info('[가짜] 경로 사라짐')
            elif a in ("obj_ped", "obj_car", "obj_cross"):
                d = float(body.get("d") or 25.0)                   # 앞 범퍼에서 d m (차 위치는 뒷바퀴 축 기준이라 앞 길이를 더함)
                x, y, yaw = B.xy_at(B.s_now() + FRONT_M + d)
                if a == "obj_cross":                      # 경로 오른쪽 4 m 에서 1.0 m/s 로 건넘 (8초 걸어 왼쪽 4 m 까지)
                    r = math.radians(yaw - 90.0)
                    sx, sy = x + 4.0 * math.cos(r), y + 4.0 * math.sin(r)
                    B.scripted_objects.append({"id": f"cross{t:.0f}", "cls": "pedestrian", "x": sx, "y": sy,
                                               "vx": -1.0 * math.cos(r), "vy": -1.0 * math.sin(r), "t0": t, "t1": t + 8})
                    core.info(f'[가짜] {d:.0f} m 앞에서 보행자가 오른쪽에서 건넘')
                else:
                    cls, name = ("pedestrian", "보행자") if a == "obj_ped" else ("car", "선 차")
                    dur = float(30.0 if body.get("dur") is None else body.get("dur"))   # 0 이하 = 안 사라짐 (지우기 누를 때까지)
                    B.scripted_objects.append({"id": f"{cls}{t:.0f}", "cls": cls, "x": x, "y": y, "t0": t,
                                               "t1": t + dur if dur > 0 else 1e18})
                    core.info(f'[가짜] {d:.0f} m 앞 차로에 {name} ' + (f'{dur:.0f}초' if dur > 0 else '(지울 때까지)'))
            elif a in ("obj_bike", "obj_bike_lead"):        # 킥보드·자전거 (인지 종류 bicycle). 서 있음 / 앞에서 같은 방향 3 m/s
                d = float(body.get("d") or 25.0)
                dur = float(30.0 if body.get("dur") is None else body.get("dur"))
                s0 = B.s_now() + FRONT_M + d
                if a == "obj_bike":
                    x, y, _ = B.xy_at(s0)
                    B.scripted_objects.append({"id": f"bike{t:.0f}", "cls": "bicycle", "x": x, "y": y, "t0": t,
                                               "t1": t + dur if dur > 0 else 1e18})
                    core.info(f'[가짜] {d:.0f} m 앞 차로에 킥보드 서 있음')
                else:
                    B.lead_objects.append({"id": f"bikeL{t:.0f}", "cls": "bicycle", "s0": s0, "v": 3.0, "t0": t,
                                           "t1": t + (dur if dur > 0 else 120.0)})
                    core.info(f'[가짜] {d:.0f} m 앞에서 킥보드가 같은 방향으로 3 m/s (11 km/h)')
            elif a == "obj_clear":
                B.scripted_objects.clear()
                B.lead_objects.clear()
                core.info('[가짜] 넣은 물체 다 지움')
            elif a == "fail_depart":
                B.fail_depart += 1
                core.info('[가짜] 다음 출발 1번 실패')
            else:
                return {"ok": False}
        return {"ok": True}
    return sim_cmd


if __name__ == '__main__':
    main()
