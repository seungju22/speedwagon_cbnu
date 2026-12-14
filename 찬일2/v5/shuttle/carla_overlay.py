"""CARLA 관전자 화면에 정류장 이름·상태, 셔틀 상태, 유턴 대기를 글자로 띄운다 (loop8_carla 와 같음 + 유턴).
지도 좌표 (x, y) -> CARLA (x, -y)."""
import threading
import time


class CarlaOverlay:
    LIFE = 1.0

    def __init__(self, core, host="localhost", port=2000, alive=lambda: True):
        self.core = core
        self.R = core.R
        self.host, self.port = host, port
        self.alive = alive
        self.world = None
        self.z = {}
        threading.Thread(target=self.run, daemon=True).start()

    def connect(self):
        import carla
        self.carla = carla
        client = carla.Client(self.host, self.port)
        client.set_timeout(10.0)
        self.world = client.get_world()
        cmap = self.world.get_map()
        pts = {k: self.R.locations[k]["goal"][:2] for k in self.R.order}
        for u in self.R.uturns:
            pts["U:" + u["name"]] = u["entry"]
        for k, (x, y) in pts.items():      # 높이는 도로면에 맞춤 (캠퍼스는 높낮이가 있음)
            wp = cmap.get_waypoint(carla.Location(x=x, y=-y, z=0.0), project_to_road=True)
            self.z[k] = wp.transform.location.z if wp else 0.0

    def ego(self):
        for a in self.world.get_actors().filter('vehicle.*'):
            if a.attributes.get('role_name') == 'ego_vehicle':
                return a
        return None

    def run(self):
        try:
            self.connect()
        except Exception as e:
            self.core.warn(f'CARLA 화면 표시를 건너뜁니다 (carla 연결 실패: {e}). 셔틀 운행과 패널은 그대로 됩니다.')
            return
        self.core.info('CARLA 화면에 정류장 표시를 띄웁니다.')
        last_sim, ego, last_look = -1e9, None, 0.0
        while self.alive():
            try:
                sim_t = self.world.get_snapshot().timestamp.elapsed_seconds
                if sim_t - last_sim >= self.LIFE * 0.9:
                    last_sim = sim_t
                    if ego is None and time.time() - last_look > 3.0:
                        last_look = time.time()
                        ego = self.ego()
                    ego = self.draw(ego)
            except Exception as e:
                self.core.warn(f'CARLA 표시 오류: {e} (3초 뒤 다시)')
                time.sleep(3.0)
            time.sleep(0.2)

    def draw(self, ego):
        carla = self.carla
        dbg = self.world.debug
        C = carla.Color
        s = self.core.snapshot(since=10 ** 9)
        st, reqs = s["state"], s["requests"]
        for k in self.R.order:
            x, y = self.R.locations[k]["goal"][:2]
            z = self.z.get(k, 0.0)
            r = reqs.get(k)
            sub = ""
            if st == "DWELL" and k == s["dwell_key"]:
                col, sub = C(40, 220, 60), f"DOOR OPEN {s['dwell_left']:.0f}s"
            elif st == "IDLE" and k == s["here"]:
                col, sub = C(40, 120, 255), "PRESS DEST" if s["await_dest"] else "IDLE"
            elif k == s["goal"] and st in ("MOVING", "STARTING", "HALTED", "ESTOP"):
                col, sub = C(40, 120, 255), "NEXT STOP"
            elif r:
                col = C(255, 210, 20)
            else:
                col = C(170, 170, 170)
            if r:
                tags = [t for t, on in (("WAITING", r["station"]), ("GET OFF", r["dest"])) if on]
                sub = (sub + " " if sub else "") + "+".join(tags)
            loc = carla.Location(x=x, y=-y, z=z)
            dbg.draw_point(loc + carla.Location(z=0.6), size=0.35, color=col, life_time=self.LIFE)
            dbg.draw_line(loc + carla.Location(z=0.2), loc + carla.Location(z=4.5), thickness=0.08,
                          color=col, life_time=self.LIFE)
            dbg.draw_string(loc + carla.Location(z=6.0), f"{k} {self.R.locations[k]['en']}", draw_shadow=True,
                            color=col, life_time=self.LIFE)
            if sub:
                dbg.draw_string(loc + carla.Location(z=5.0), sub, draw_shadow=True, color=col, life_time=self.LIFE)
        for u in self.R.uturns:
            x, y = u["entry"]
            z = self.z.get("U:" + u["name"], 0.0)
            ut = s["uturn"]
            waiting = ut and ut["name"] == u["name"] and ut["status"] == "wait"
            col = C(255, 80, 60) if waiting else C(120, 120, 120)
            txt = f"U-TURN WAIT {ut['wait_s']:.0f}s" if waiting else "U-TURN"
            dbg.draw_string(carla.Location(x=x, y=-y, z=z + 3.0), txt, draw_shadow=True, color=col,
                            life_time=self.LIFE)
        if ego is not None:
            try:
                el = ego.get_location()
            except RuntimeError:
                return None
            head = ("!! EMERGENCY STOP !!" if st == "ESTOP" else f"SHUTTLE {st}") + (
                f" -> {self.R.locations[s['goal']]['en']}" if s["goal"] in self.R.locations
                and st in ("MOVING", "STARTING") else "")
            door = "DOOR OPEN" if s["door_open"] else "DOOR CLOSED"
            dbg.draw_string(el + carla.Location(z=3.6), head, draw_shadow=True,
                            color=C(255, 60, 60) if st == "ESTOP" else C(255, 240, 80), life_time=self.LIFE)
            dbg.draw_string(el + carla.Location(z=3.0), f"{door}  {s['speed'] * 3.6:.0f} km/h",
                            draw_shadow=True, color=C(255, 255, 255), life_time=self.LIFE)
            if s["alert"]:
                dbg.draw_string(el + carla.Location(z=4.2), "CHECK: " + ("STUCK" if "서 있음" in s["alert"] else "U-TURN"),
                                draw_shadow=True, color=C(255, 120, 0), life_time=self.LIFE)
        return ego
