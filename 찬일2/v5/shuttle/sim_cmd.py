"""가짜 시뮬레이터 패널의 "가짜 시뮬레이터" 칸 명령 (배속, 고장, 장애물). sim_panel.py 와 브라우저판이 같이 씀"""
import math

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
                    core.info(f'[가짜] {d:.0f} m 앞에서 킥보드가 같은 방향으로 11 km/h')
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
