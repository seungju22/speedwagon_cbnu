#!/usr/bin/env python3
"""CARLA 시연을 사람 손 없이 한 바퀴 돌리고 화면을 녹화한다 (패널 버튼을 대신 누름).

    # frozen_up.sh -> run_all.sh 가 떠 있는 상태에서 터미널 C:
    ~/campus_mobility_sim/.venv-carla/bin/python ~/speedwagon_cbnu/찬일2/v5/tools/auto_demo.py
    # 녹화 없이: --no-record      장면 고르기: --scenes 1,2,3,4,5

장면 (각 장면에 시간 제한이 있어 막혀도 다음으로 넘어감)
  1 정문 -> 양성재 호출, 정차                     (확인: 양성재에서 문 열림)
  2 탑승, 도착지 도서관 북문 (T자 경유점 지남)
  3 가는 길에 CARLA 정지 차(30 m 앞, 차로 가운데) -> 정지 또는 회피 -> 치우면 재출발, 이어서 길 건너는 CARLA 보행자
    (--obstacles virtual 이면 화면에 안 보이는 성주 가상 물체 inject static/cross)
  4 도서관 북문 -> 개성재, 유턴 앞에서 CARLA 맞은편 차 (유턴 대기 -> 지나간 뒤 유턴)
  5 차 안 버튼·정류장 호출: 출발 직전 문열림(다시 엶), 가는 길 정문 호출(목표 앞당김), 주행 중 문열림(무시)·문닫힘,
    하차벨 켜고 취소, 비상정지 5초 -> 해제, 후문 호출 취소
끝나면: 녹화 멈춤, 판단 기록 꺼냄(./auto_demo_<시각>/), 장면별 결과 result.txt, (있으면) log_summary 표,
        그리고 **CARLA·Autoware 를 끔** (v4/demo_down.sh). 켜 둔 채로 두려면 --keep (문라이트로 직접 보며 이어서 할 때)

녹화: ffmpeg x11grab 으로 화면 전체 (X11 세션일 때). ffmpeg 이 없으면 `sudo apt install ffmpeg`, Wayland 면 직접 녹화(화면 녹화 단축키)
맞은편 차는 CARLA 파이썬(carla 모듈)이 있어야 해서 .venv-carla 파이썬으로 실행. 없으면 장면 4는 맞은편 차 없이 감
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import threading
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
STOPS = {"1": (381.359, 888.625), "2": (213.943, 550.964), "3": (890.607, 341.257),
         "4": (572.856, 566.148), "5": (654.066, 681.836), "6": (586.007, 913.054)}
NAME = {"1": "정문", "2": "양성재", "3": "후문", "4": "도서관남문", "5": "도서관북문", "6": "개성재"}
UTURN_ENTRY, UTURN_EXIT = (699.265, 649.578), (698.273, 658.517)
CT = os.environ.get("CT", "i1_aw")


class CarlaProps:
    """CARLA 에 진짜 물체를 세움 (영상에 보이게). 정답 객체(gt_objects2)가 차는 35 m, 보행자는 17.5 m 안에서 잡음"""

    def __init__(self, log):
        import carla
        self.carla, self.log = carla, log
        self.client = carla.Client("localhost", 2000)
        self.client.set_timeout(20.0)
        self.world = self.client.get_world()
        self.map = self.world.get_map()
        self.bps = self.world.get_blueprint_library()
        self.actors = []

    def ego(self):
        return next((v for v in self.world.get_actors().filter("vehicle.*")
                     if v.attributes.get("role_name") == "ego_vehicle"), None)

    def ahead(self, d):
        """자차가 갈 길(Autoware 궤적)을 따라 d m 앞 지점의 차로 가운데. 궤적을 못 읽으면 CARLA 차로를 따라 d m 앞
        (12/16t: CARLA 차로만 따라가면 갈림길에서 셔틀이 안 가는 차로에 세워짐)"""
        e = self.ego()
        if e is None:
            return None
        xy = self.route_point(d)
        if xy is not None:
            wp = self.map.get_waypoint(self.carla.Location(x=xy[0], y=-xy[1], z=e.get_location().z),
                                       project_to_road=True, lane_type=self.carla.LaneType.Driving)
            if wp is not None:
                return wp
        wp = self.map.get_waypoint(e.get_location(), project_to_road=True, lane_type=self.carla.LaneType.Driving)
        nx = wp.next(d)
        return nx[0] if nx else None

    def route_point(self, d):
        """12/16t /planning/trajectory 에서 셔틀 앞 d m 점 (지도 좌표). 궤적이 d 보다 짧으면 끝점 방향으로 늘림"""
        try:
            r = subprocess.run(["docker", "exec", "-u", "1000:1000", CT, "bash", "-c",
                                "source /opt/autoware/setup.bash; timeout 4 ros2 topic echo --once /planning/trajectory"],
                               capture_output=True, text=True, timeout=10)
            import re
            P = [(float(a), float(b)) for a, b in re.findall(r"position:\s*\n\s*x: ([-\d.e]+)\s*\n\s*y: ([-\d.e]+)", r.stdout)]
            e = self.ego().get_location()
            ex, ey = e.x, -e.y
            i0 = min(range(len(P)), key=lambda i: math.hypot(P[i][0] - ex, P[i][1] - ey))
            s = 0.0
            for i in range(i0, len(P) - 1):
                s += math.hypot(P[i + 1][0] - P[i][0], P[i + 1][1] - P[i][1])
                if s >= d:
                    return P[i + 1]
            (x0, y0), (x1, y1) = P[-2], P[-1]
            L = math.hypot(x1 - x0, y1 - y0) or 1.0
            return (x1 + (x1 - x0) / L * (d - s), y1 + (y1 - y0) / L * (d - s))
        except Exception:
            return None

    def parked_car(self, d=30.0):
        wp = self.ahead(d)
        if wp is None:
            return None
        tf = wp.transform
        tf.location.z += 0.3
        bp = self.bps.find("vehicle.tesla.model3")
        bp.set_attribute("role_name", "scenario_obstacle")
        car = self.world.try_spawn_actor(bp, tf)
        if car is not None:
            car.apply_control(self.carla.VehicleControl(hand_brake=True, brake=1.0))
            self.actors.append(car)
            self.log(f"  CARLA 정지 차 세움: 자차 앞 {d:.0f} m (road {wp.road_id} lane {wp.lane_id})")
        return car

    def crossing_walker(self, d=22.0, side=4.0, speed=1.4):
        wp = self.ahead(d)
        if wp is None:
            return None
        tf = wp.transform
        r = tf.get_right_vector()
        loc = tf.location + self.carla.Location(x=r.x * side, y=r.y * side, z=1.0)
        bp = self.bps.filter("walker.pedestrian.*")[0]
        w = self.world.try_spawn_actor(bp, self.carla.Transform(loc, tf.rotation))
        if w is not None:
            self.actors.append(w)
            w.apply_control(self.carla.WalkerControl(direction=self.carla.Vector3D(-r.x, -r.y, 0.0), speed=speed))
            self.log(f"  CARLA 보행자: 자차 앞 {d:.0f} m 오른쪽 {side:.0f} m 에서 길을 건넘 ({speed * 3.6:.0f} km/h)")
        return w

    def standing_walker(self, d=35.0):
        """12/16t 차로 가운데에 서서 안 비키는 사람 (우회 장면)"""
        wp = self.ahead(d)
        if wp is None:
            return None
        tf = wp.transform
        bp = self.bps.find("walker.pedestrian.0001")
        bp.set_attribute("role_name", "scenario_ped")
        w = self.world.try_spawn_actor(bp, self.carla.Transform(tf.location + self.carla.Location(z=1.0), tf.rotation))
        if w is not None:
            self.actors.append(w)
            self.log(f"  CARLA 보행자: 자차 앞 {d:.0f} m 차로 가운데에 서 있음 (안 비킴)")
        return w

    def behind_ego(self, actor, m=3.0):
        """12/16t 물체가 셔틀 뒤로 m 넘게 빠졌는가"""
        e = self.ego()
        if e is None or actor is None or not actor.is_alive:
            return False
        tf = e.get_transform(); f = tf.get_forward_vector(); q = actor.get_location()
        return (q.x - tf.location.x) * f.x + (q.y - tf.location.y) * f.y < -m

    def gap(self, actor):
        e = self.ego()
        if e is None or actor is None or not actor.is_alive:
            return None
        return e.get_location().distance(actor.get_location())

    def remove(self, actor):
        try:
            if actor is not None and actor.is_alive:
                actor.destroy()
        except Exception:
            pass

    def clear(self):
        for a in self.actors:
            self.remove(a)
        self.actors = []


class Demo:
    def __init__(self, a):
        self.a = a
        self.url = f"http://localhost:{a.port}"
        self.out = os.path.abspath(f"auto_demo_{time.strftime('%m%d_%H%M%S')}")
        os.makedirs(self.out, exist_ok=True)
        self.results = []
        self.t0 = time.time()
        self.rec = None

    # ---------- 공통 ----------
    def say(self, msg):
        line = f"[{time.time() - self.t0:6.0f}s] {msg}"
        print(line, flush=True)
        with open(os.path.join(self.out, "progress.txt"), "a", encoding="utf-8") as f:
            f.write(line + "\n")

    def state(self, since=999999999):
        try:
            with urllib.request.urlopen(self.url + f"/api/state?since={since}", timeout=3) as r:
                return json.loads(r.read())
        except Exception:
            return None

    def cmd(self, c, stop=None):
        body = json.dumps({"cmd": c, "stop": stop}).encode()
        req = urllib.request.Request(self.url + "/api/cmd", data=body, headers={"Content-Type": "application/json"})
        try:
            with urllib.request.urlopen(req, timeout=3) as r:
                ok = json.loads(r.read()).get("ok")
        except Exception as e:
            ok = False
            self.say(f"  버튼 {c} {stop or ''} 실패: {e}")
        self.say(f"  버튼: {c} {NAME.get(stop, stop or '')}")
        return ok

    def sv(self, text):
        try:
            r = subprocess.run(["docker", "exec", "-u", "1000:1000", CT, "bash", "-c",
                                "source /opt/autoware/setup.bash; ros2 topic pub -1 /safety_supervisor/cmd "
                                f"std_msgs/msg/String \"{{data: '{text}'}}\""], capture_output=True, text=True, timeout=30)
            res = '보냄' if r.returncode == 0 else '실패 ' + r.stderr[-200:]
        except Exception as e:
            res = f'실패 {e}'
        self.say(f"  안전 감시 명령: {text} ({res})")

    def wait(self, cond, timeout, what):
        t = time.time()
        while time.time() - t < timeout:
            s = self.state()
            if s is not None and cond(s):
                return s
            time.sleep(0.5)
        self.say(f"  시간 초과 ({timeout:.0f}초): {what}")
        return None

    def dwell(self, k):
        return lambda s: s["state"] == "DWELL" and s.get("dwell_key") == k

    def dist(self, s, xy):
        p = s.get("pose")
        return math.hypot(p["x"] - xy[0], p["y"] - xy[1]) if p else 1e9

    def result(self, name, ok, note=""):
        self.results.append((name, ok, note))
        self.say(f"{'✅' if ok else '❌'} {name} {note}")

    # ---------- 녹화 ----------
    def start_record(self):
        if self.a.no_record:
            return
        if os.environ.get("XDG_SESSION_TYPE", "x11") != "x11":
            self.say("Wayland 세션이라 자동 녹화 못 함 -> 화면 녹화를 직접 켜 주세요 (Ctrl+Shift+Alt+R 또는 PrtSc 메뉴)")
            return
        if not shutil.which("ffmpeg"):
            self.say("ffmpeg 없음 -> 녹화 없이 진행 (sudo apt install ffmpeg 뒤 다시 하면 녹화됨)")
            return
        try:
            size = subprocess.run("xdpyinfo | awk '/dimensions/{print $2}'", shell=True, capture_output=True,
                                  text=True).stdout.strip() or "1920x1080"
        except Exception:
            size = "1920x1080"
        path = os.path.join(self.out, "demo.mkv")      # mkv: 녹화가 강제로 끊겨도 그때까지 재생됨 (mp4 는 마무리 못 하면 통째로 못 봄)
        self.rec_path = path
        self.rec = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-y", "-f", "x11grab", "-framerate", "15",
                                     "-video_size", size, "-i", os.environ.get("DISPLAY", ":0"),
                                     "-c:v", "libx264", "-preset", "veryfast", "-crf", "28", "-pix_fmt", "yuv420p", path],
                                    stdin=subprocess.PIPE)
        self.say(f"녹화 시작 ({size}) -> {path}")

    def stop_record(self):
        if self.rec and self.rec.poll() is None:
            try:
                self.rec.communicate(b"q", timeout=120)      # ffmpeg 정상 종료 (밀린 프레임 인코딩 + 파일 마무리)
            except Exception:
                self.rec.terminate()
                try:
                    self.rec.wait(30)
                except Exception:
                    self.rec.kill()
            self.say("녹화 끝")
            mp4 = self.rec_path[:-4] + ".mp4"                # 재생기 호환용 mp4 사본 (다시 인코딩 없이 담기만 바꿈)
            r = subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", self.rec_path, "-c", "copy",
                                "-movflags", "+faststart", mp4])
            self.say(f"영상: {mp4 if r.returncode == 0 else self.rec_path}")

    # ---------- CARLA 맞은편 차 ----------
    def oncoming(self, stop_evt, log):
        try:
            import carla
        except ImportError:
            log("carla 모듈 없음 -> 맞은편 차 없이 진행 (.venv-carla 파이썬으로 실행해야 함)")
            return
        try:
            client = carla.Client("localhost", 2000)
            client.set_timeout(20.0)
            world = client.get_world()
            cmap = world.get_map()
            to_c = lambda xy: carla.Location(x=xy[0], y=-xy[1], z=0.0)   # noqa: E731
            entry = to_c(UTURN_ENTRY)
            exit_wp = cmap.get_waypoint(to_c(UTURN_EXIT), project_to_road=True, lane_type=carla.LaneType.Driving)
            # 맞은편 차로를 따라 가는 길(1 m 간격): 나오는 점 35 m 뒤 -> 나오는 점 지나 40 m
            # 12/15 아침: 일정 속도 직진만 시켰더니 굽은 길에서 차로를 벗어나 유턴 자리에 못 옴 + 너무 일찍(45 m) 띄워 셔틀이 오기 전에 지나감
            #  -> 차로 점을 매 틱 따라가게(위치·방향을 직접 맞춤) + 셔틀이 유턴 들어가는 점 25 m 안(셔틀 유턴 확인 시작 거리)에 오면 출발
            BACK, PASS, SPEED, TRIGGER = 35.0, 40.0, 3.0, 25.0
            start_wp = exit_wp.previous(BACK)[0]
            path = [start_wp]
            while len(path) < BACK + PASS:
                nx = path[-1].next(1.0)
                if not nx:
                    break
                path.append(nx[0])
            bp = world.get_blueprint_library().find("vehicle.audi.a2")
            bp.set_attribute("role_name", "scenario_oncoming")
            car, dist, t_prev = None, 0.0, None
            log(f"  맞은편 차 준비: road {start_wp.road_id} lane {start_wp.lane_id}, 길 {len(path)} m, 셔틀이 유턴 {TRIGGER:.0f} m 앞에 오면 {SPEED * 3.6:.0f} km/h 로 출발")
            while not stop_evt.is_set():
                snap = world.wait_for_tick(10.0)
                t_now = snap.timestamp.elapsed_seconds
                ego = next((v for v in world.get_actors().filter("vehicle.*")
                            if v.attributes.get("role_name") == "ego_vehicle"), None)
                if ego is None:
                    continue
                if car is None:
                    if ego.get_location().distance(entry) < TRIGGER:
                        tf = carla.Transform(start_wp.transform.location + carla.Location(z=0.5), start_wp.transform.rotation)
                        car = world.try_spawn_actor(bp, tf)
                        if car is not None:
                            car.enable_constant_velocity(carla.Vector3D(SPEED, 0.0, 0.0))   # 앞으로 (인지 쪽 속도 값용)
                            t_prev = t_now
                            log(f"  CARLA 맞은편 차 출발 (셔틀-유턴 {ego.get_location().distance(entry):.0f} m)")
                        else:
                            log("  맞은편 차를 못 만듦 (자리에 뭔가 있음)")
                            return
                    continue
                dist += SPEED * max(0.0, t_now - t_prev)
                t_prev = t_now
                i = int(dist)
                if i >= len(path) - 1:
                    car.destroy()
                    car = None
                    log("  CARLA 맞은편 차 지나감, 지움")
                    return
                w = path[i].transform
                car.set_transform(carla.Transform(w.location + carla.Location(z=0.1), w.rotation))   # 차로 따라감
        except Exception as e:
            log(f"  맞은편 차 오류: {e!r}")
        finally:
            try:
                if car is not None and car.is_alive:
                    car.destroy()
            except Exception:
                pass

    # ---------- 장면 ----------
    def scene1(self):
        self.say("== 장면 1: 양성재 호출 -> 정차")
        self.cmd("call", "2")
        s = self.wait(self.dwell("2"), 400, "양성재 정차")
        self.result("1 호출·정차(양성재)", s is not None and s["door_open"])

    def props(self):
        if self.a.obstacles != "real":
            return None
        if getattr(self, "_props", None) is None:
            try:
                self._props = CarlaProps(self.say)
            except Exception as e:
                self.say(f"CARLA 물체를 못 만듦 ({e!r}) -> 가상 물체(성주 inject)로")
                self._props = False
        return self._props or None

    def scene3_real(self, P):
        """CARLA 에 진짜 정지 차·건너는 보행자 (영상에 보임)"""
        car, t0 = None, time.time()
        while car is None and time.time() - t0 < 60:     # 12/16t: 교차로 등 자리 없으면 3 s 마다 다시
            car = P.parked_car(30.0)
            if car is None:
                time.sleep(3.0)
        if car is None:
            self.result("3a CARLA 정지 차", False, "만들 자리 없음")
            return
        gmin, stopped, t = 1e9, None, time.time()
        while time.time() - t < 45:                      # 서거나(안전 감시·Autoware) 비켜 감(회피)
            g = P.gap(car)
            if g is not None:
                gmin = min(gmin, g)
            s = self.state() or {}
            if s.get("speed", 9) < 0.05 and g is not None and g < 15:
                stopped = s
                break
            time.sleep(0.2)
        self.result("3a CARLA 정지 차 앞에서 정지(또는 회피), 부딪치지 않음", gmin > 4.5,
                    f"최소 간격(중심) {gmin:.1f} m, " + ((stopped or {}).get("stop_why") or "회피/통과"))
        time.sleep(8)
        P.remove(car)                                    # 차가 빠짐
        self.say("  CARLA 정지 차 치움")
        moved = self.wait(lambda s: s["speed"] > 1.0, 60, "차 치운 뒤 재출발")
        self.result("3b 장애물 치운 뒤 재출발", moved is not None)
        time.sleep(15)
        w = P.crossing_walker(22.0, 4.0, 1.4)
        gmin, t = 1e9, time.time()
        while time.time() - t < 20:
            g = P.gap(w)
            if g is not None:
                gmin = min(gmin, g)
            time.sleep(0.2)
        P.remove(w)
        s = self.wait(lambda s: s["speed"] > 0.5, 40, "보행자 지나간 뒤 주행")
        self.result("3c 건너는 보행자에 안 부딪치고 다시 주행", s is not None and gmin > 2.5, f"최소 간격(중심) {gmin:.1f} m")
        # 12/16t 3d: 길을 막고 안 비키는 사람 -> 서서 기다렸다가, 안전하고 공간이 있으면 옆으로 비켜 지나감
        time.sleep(12)
        w = P.standing_walker(35.0)
        if w is None:
            self.result("3d 길 막은 사람: 기다렸다가 안전할 때 우회", False, "세울 자리 없음")
            return
        gmin, stopped, passed, t = 1e9, False, False, time.time()
        while time.time() - t < 120:
            g = P.gap(w)
            if g is not None:
                gmin = min(gmin, g)
            s = self.state() or {}
            if s.get("speed", 9) < 0.05 and g is not None and g < 20:
                stopped = True
            if P.behind_ego(w, 3.0):
                passed = True
                break
            time.sleep(0.2)
        P.remove(w)
        self.result("3d 길 막은 사람: 기다렸다가 안전할 때 우회", stopped and passed and gmin > 1.5,
                    f"섬 {stopped}, 지나감 {passed}, 최소 간격(중심) {gmin:.1f} m, {time.time() - t:.0f}s")

    def scene2_3(self):
        self.say("== 장면 2·3: 탑승, 도착지 도서관 북문 + 장애물·보행자")
        s = self.state()
        if not (s and s["state"] == "DWELL"):
            self.cmd("call", "2")
            self.wait(self.dwell("2"), 400, "양성재 정차")
        self.cmd("dest", "5")
        # 12/16t: 지금 노선은 양성재 -> 도서관 북문을 후문으로 돌지 않고 감 -> 양성재를 50 m 넘게 떠나 속도가 나면 장애물
        s = self.wait(lambda s: s["state"] == "MOVING" and s["speed"] > 2.5 and self.dist(s, STOPS["2"]) > 50, 300, "양성재 떠나 속도 냄")
        self.result("2 양성재 출발, 도서관 북문으로 주행", s is not None)
        P = self.props()
        if P is not None:
            self.scene3_real(P)
            s = self.wait(self.dwell("5"), 900, "도서관 북문 정차")
            self.result("2 도서관 북문 도착", s is not None)
            return
        self.sv("inject static 25")
        s = self.wait(lambda s: s["speed"] < 0.05, 40, "장애물 앞 정지")
        why = (s or {}).get("stop_why") or ""
        self.result("3a 가상 장애물 앞 정지", s is not None, why)
        stuck = False
        t = time.time()
        while time.time() - t < 60:
            s = self.state(since=0) or {}
            if any("경로를 다시" in m.get("text", "") for m in s.get("msgs", []) if isinstance(m, dict)):
                stuck = True
            if s.get("speed", 0) > 1.0:
                break
            time.sleep(0.5)
        self.result("3b 장애물 사라진 뒤 재출발 (경로 다시 걸기 없이)", (self.state() or {}).get("speed", 0) > 0.5 and not stuck)
        time.sleep(15)
        self.sv("inject cross 25 3 5")
        s = self.wait(lambda s: s["speed"] > 0.5, 45, "보행자 지나간 뒤 주행")
        self.result("3c 건너는 보행자 지나간 뒤 계속 주행", s is not None)
        s = self.wait(self.dwell("5"), 900, "도서관 북문 정차")
        self.result("2 도서관 북문 도착", s is not None)

    def scene4(self):
        self.say("== 장면 4: 도서관 북문 -> 개성재, 유턴 앞 맞은편 차")
        s = self.state()
        if not (s and s["state"] == "DWELL" and s.get("dwell_key") == "5"):
            self.cmd("call", "5")
            self.wait(self.dwell("5"), 1200, "도서관 북문 정차")
        stop_evt = threading.Event()
        th = threading.Thread(target=self.oncoming, args=(stop_evt, self.say), daemon=True)
        th.start()
        self.cmd("dest", "6")
        held = False
        t = time.time()
        while time.time() - t < 600:
            s = self.state() or {}
            if s.get("uturn") and (s.get("hold") or (s.get("uturn") or {}).get("wait_s", 0) > 0):
                if not held:
                    self.say(f"  유턴 대기 중: {s.get('uturn')}")
                held = True
            if s.get("state") == "DWELL" and s.get("dwell_key") == "6":
                break
            time.sleep(0.5)
        stop_evt.set()
        s = self.state() or {}
        self.result("4a 유턴 앞 맞은편 차에 대기", held)
        self.result("4b 개성재 도착", s.get("state") == "DWELL" and s.get("dwell_key") == "6")

    def scene5(self):
        self.say("== 장면 5: 차 안 버튼·정류장 호출 (출발 직전 문열림, 가는 길 호출, 주행 중 문열림·하차벨, 비상정지, 취소)")
        s = self.wait(lambda s: s["state"] in ("DWELL", "IDLE"), 120, "정차·대기 상태")
        if s and s["state"] == "IDLE":
            self.cmd("open")
            s = self.wait(lambda s: s["state"] == "DWELL", 20, "문 열림")
        here = (s or {}).get("dwell_key")
        self.cmd("call", "3")
        self.cmd("close")
        self.wait(lambda s: s["state"] != "DWELL", 15, "문 닫힘")
        st = self.state() or {}
        self.say(f"  문열림 누르기 직전: 상태 {st.get('state')} 속도 {st.get('speed', 0) * 3.6:.1f} km/h")
        self.cmd("open")                                   # 문 닫고 떠나려는 순간 문열림
        time.sleep(0.5)
        msgs = [m.get("text", "") for m in ((self.state(since=0) or {}).get("msgs") or []) if isinstance(m, dict)]
        self.say(f"  패널 답: {msgs[-1] if msgs else '-'}")
        s = self.wait(lambda s: s["state"] == "DWELL" and s.get("dwell_key") == here, 10, "문 다시 열림")
        self.result("5a 출발 직전 문열림 -> 같은 정류장에서 다시 엶", s is not None)
        self.wait(lambda s: s["state"] == "MOVING", 60, "출발")
        time.sleep(5)
        self.cmd("call", "1")
        s = self.wait(self.dwell("1"), 600, "정문 정차")
        self.result("5b 가는 길 정문 호출 -> 정문 먼저 정차", s is not None)
        self.wait(lambda s: s["state"] == "MOVING" and s["speed"] > 2.0, 120, "정문 출발")
        self.cmd("open")                                   # 달리는 중 문열림 -> 안 열려야 함
        time.sleep(1.5)
        s = self.state() or {}
        self.result("5c 주행 중 문열림 무시", s.get("state") == "MOVING" and not s.get("door_open"))
        self.cmd("close")
        self.cmd("bell")
        time.sleep(1.5)
        on = (self.state() or {}).get("bell")
        self.cmd("bell")                                   # 다시 누르면 취소
        time.sleep(1.5)
        self.result("5d 하차벨 켜기·다시 눌러 취소", bool(on) and not (self.state() or {}).get("bell"))
        self.cmd("estop")
        s = self.wait(lambda s: s["speed"] < 0.05, 20, "비상정지로 정지")
        self.result("5e 비상정지", s is not None and s["state"] == "ESTOP")
        time.sleep(5)
        self.cmd("resume")
        s = self.wait(lambda s: s["state"] == "MOVING" and s["speed"] > 0.5, 60, "해제 뒤 재출발")
        self.result("5f 해제 뒤 이어서 주행", s is not None)
        time.sleep(10)
        self.cmd("call_cancel", "3")
        time.sleep(5)
        s = self.state() or {}
        self.result("5g 후문 호출 취소", not (s.get("requests") or {}).get("3"))

    # ---------- 끝 ----------
    def finish(self):
        P = getattr(self, "_props", None)
        if P:
            P.clear()
        self.stop_record()
        logs = os.path.join(self.out, "shuttle")
        try:
            subprocess.run(["docker", "cp", f"{CT}:/tmp/shuttle", logs], capture_output=True, timeout=60)
        except Exception as e:
            print(f"기록 꺼내기 실패: {e}")
        with open(os.path.join(self.out, "result.txt"), "w", encoding="utf-8") as f:
            for n, ok, note in self.results:
                f.write(f"{'O' if ok else 'X'} {n} {note}\n")
        print("\n===== 결과 =====")
        for n, ok, note in self.results:
            print(f"{'✅' if ok else '❌'} {n} {note}")
        ls = os.path.join(HERE, "log_summary.py")
        jl = sorted(os.path.join(logs, x) for x in os.listdir(logs) if x.endswith(".jsonl")) if os.path.isdir(logs) else []
        if os.path.exists(ls) and jl:
            subprocess.run([sys.executable, ls, jl[-1], "--md", os.path.join(self.out, "summary.md")])
        print(f"\n결과 폴더: {self.out}  (demo.mp4, result.txt, progress.txt, shuttle/ 기록)")
        if self.a.keep:
            print("--keep: CARLA·Autoware 는 켜 둠. 다 쓰면 bash ~/speedwagon_cbnu/찬일2/v4/demo_down.sh")
            return
        down = os.path.join(HERE, "..", "..", "v4", "demo_down.sh")
        self.say("CARLA·Autoware 끄는 중 (v4/demo_down.sh)...")
        try:
            r = subprocess.run(["bash", down], capture_output=True, text=True, timeout=180)
            self.say("끔: " + (r.stdout.strip().splitlines() or ["?"])[-1])
        except Exception as e:
            self.say(f"끄기 실패: {e}  -> 직접 bash {down}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--keep", action="store_true", help="끝나도 CARLA·Autoware 를 끄지 않음")
    ap.add_argument("--obstacles", choices=["real", "virtual"], default="real",
                    help="real = CARLA 에 진짜 정지 차·보행자 (영상에 보임, 기본) / virtual = 성주 안전 감시 가상 물체")
    ap.add_argument("--scenes", default="1,2,4,5", help="1=호출, 2=탑승+장애물(3 포함), 4=유턴, 5=버튼")
    a = ap.parse_args()
    d = Demo(a)
    if d.state() is None:
        sys.exit(f"패널({d.url})에 연결 안 됨: run_all.sh 가 떠 있는지 확인")
    d.start_record()
    time.sleep(2)
    sc = a.scenes.split(",")
    try:
        if "1" in sc:
            d.scene1()
        if "2" in sc or "3" in sc:
            d.scene2_3()
        if "4" in sc:
            d.scene4()
        if "5" in sc:
            d.scene5()
    except KeyboardInterrupt:
        d.say("중간에 멈춤")
    finally:
        d.finish()


if __name__ == "__main__":
    main()
