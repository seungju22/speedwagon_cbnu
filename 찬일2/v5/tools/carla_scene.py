#!/usr/bin/env python3
"""CARLA 시뮬레이션 도중에 장애물·보행자·차를 넣고 빼는 웹 패널 (http://localhost:8770).

    ~/campus_mobility_sim/.venv-carla/bin/python ~/speedwagon_cbnu/찬일2/v5/tools/carla_scene.py [--port 8770]

- 넣는 자리는 모두 "자차(ego_vehicle) 차로를 따라 d m 앞" 기준. CARLA 화면에 실제로 보이고,
  정답 인지(gt_objects2)가 잡아 Autoware·안전 감시·판단이 실제로 반응한다
  (gt_objects2: 차 35 m, 보행자 17.5 m, 장애물 소품 12.5 m 안. 소품은 role_name 이 obstacle 이어야 잡음)
- 넣을 수 있는 것: 선 차(같은 차로 / 맞은편 차로), 콘·상자, 건너는 보행자, 차로에 서 있는 보행자,
  맞은편에서 오는 차, 앞에서 천천히 가는 차. 움직이는 차는 차로 점을 매 틱 따라감(굽은 길에서도 차로 위)
- 빼기: 하나씩 / 마지막 것 / 전부. 이 패널을 끄면(Ctrl+C) 넣은 것은 다 지움
- 브리지가 동기 모드로 틱을 돌리는 동안 같이 띄움 (이 도구는 틱을 돌리지 않고 따라가기만 함)
"""
import argparse
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import carla

PAGE = r"""<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>CARLA 장면 패널</title>
<style>
body{font-family:system-ui,sans-serif;background:#16191d;color:#e8ebee;margin:0;padding:16px;max-width:760px}
h1{font-size:18px;margin:0 0 4px} p.s{color:#9aa3ab;margin:0 0 14px;font-size:13px}
.card{background:#22272d;border-radius:10px;padding:12px;margin-bottom:12px}
.row{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:6px 0}
button{background:#3a4350;color:#fff;border:0;border-radius:8px;padding:9px 12px;font-size:14px;cursor:pointer}
button:hover{background:#4a5563} button.red{background:#b3372c} button.red:hover{background:#cc4236}
label{font-size:13px;color:#b9c1c8} input,select{width:64px;background:#111417;color:#fff;border:1px solid #3a4350;border-radius:6px;padding:5px}
select{width:auto} table{width:100%;border-collapse:collapse;font-size:13px} td,th{padding:5px;border-bottom:1px solid #2f353c;text-align:left}
#msg{font-size:13px;color:#ffd75a;min-height:18px}
</style>
<h1>CARLA 장면 패널</h1><p class="s">자차 <b>앞 범퍼에서</b> 차로를 따라 <b>d m 앞</b>에 넣습니다. 넣은 것은 CARLA 화면에 보이고 인지·판단이 실제로 반응합니다. <span id="ego"></span></p>
<div class="card">
 <div class="row"><label>거리 d <input id="d" type="number" value="30" min="5" max="120"> m</label>
  <label>속도 <input id="v" type="number" value="5" step="1" min="1" max="43"> km/h</label>
  <span style="font-size:12px;color:#7d868f">(보행자 기본 5 km/h · 앞차는 7 km/h 이하면 11, 맞은편 차는 14 · 킥보드는 5 km/h 이하면 11 km/h 로 넣음)</span>
  <label>옆 <input id="side" type="number" value="4" step="0.5" min="1" max="10"> m</label>
  <label><input id="auto" type="checkbox" checked style="width:auto"> 다 건넌 보행자·지나간 차 자동으로 지움</label></div>
 <div class="row"><b style="width:70px">차</b>
  <button onclick="add('car_stopped')">앞에 선 차</button>
  <button onclick="add('car_parked')">길가에 세운 차 (비켜 가기 시험)</button>
  <button onclick="add('car_stopped_opp')">맞은편 차로에 선 차</button>
  <button onclick="add('car_lead')">앞에서 천천히 가는 차</button>
  <button onclick="add('car_oncoming')">맞은편에서 오는 차</button></div>
 <div class="row"><b style="width:70px">보행자</b>
  <button onclick="add('ped_cross_r')">오른쪽에서 건넘</button>
  <button onclick="add('ped_cross_l')">왼쪽에서 건넘</button>
  <button onclick="add('ped_stand')">차로에 서 있음</button></div>
 <div class="row"><b style="width:70px">소품</b>
  <button onclick="add('bike_stand')">킥보드(자전거) 서 있음</button>
  <button onclick="add('bike_lead')">앞에 킥보드(자전거) 감</button>
  <button onclick="add('cone')">콘</button>
  <button onclick="add('box')">상자</button>
  <button onclick="add('cones3')">콘 3개 (차로 막기)</button></div>
 <div class="row"><button class="red" onclick="rm('last')">마지막 것 빼기</button><button class="red" onclick="rm('all')">전부 빼기</button></div>
 <div id="msg"></div>
</div>
<div class="card"><table><thead><tr><th>#</th><th>무엇</th><th>자차와 거리</th><th>속도 (km/h)</th><th></th></tr></thead><tbody id="list"></tbody></table></div>
<script>
const $=id=>document.getElementById(id);
async function post(u,b){const r=await fetch(u,{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(b)});return r.json();}
async function add(kind){const r=await post("/api/add",{kind,d:+$("d").value,v:+$("v").value/3.6,side:+$("side").value,auto:$("auto").checked});$("msg").textContent=r.msg;refresh();}
async function rm(id){const r=await post("/api/remove",{id});$("msg").textContent=r.msg;refresh();}
async function refresh(){try{const s=await (await fetch("/api/list",{cache:"no-store"})).json();
 $("ego").textContent=s.ego?`자차 ${(s.ego.speed*3.6).toFixed(0)} km/h`:"(자차 없음: ego_vehicle 을 못 찾음)";
 $("list").innerHTML=s.items.map(a=>`<tr><td>${a.id}</td><td>${a.name}</td><td>${a.gap==null?"-":a.gap.toFixed(0)+" m"}</td><td>${(a.speed*3.6).toFixed(0)}</td><td><button onclick="rm(${a.id})">빼기</button></td></tr>`).join("")||'<tr><td colspan=5 style="color:#7d868f">넣은 것 없음</td></tr>';}catch(e){}}
setInterval(refresh,1000);refresh();
</script></html>"""


class Scene:
    def __init__(self, host, port):
        self.client = carla.Client(host, port)
        self.client.set_timeout(20.0)
        self.world = self.client.get_world()
        self.map = self.world.get_map()
        self.bps = self.world.get_blueprint_library()
        self.lock = threading.RLock()
        self.items = []          # {id, name, actor(s), mover?}
        self.next_id = 1
        self.t_prev = None
        threading.Thread(target=self.loop, daemon=True).start()

    # ---------- 자리 ----------
    def ego(self):
        return next((v for v in self.world.get_actors().filter("vehicle.*")
                     if v.attributes.get("role_name") == "ego_vehicle"), None)

    def ego_wp(self):
        e = self.ego()
        if e is None:
            return None
        return self.map.get_waypoint(e.get_location(), project_to_road=True, lane_type=carla.LaneType.Driving)

    def ahead(self, d):
        """자차 앞 범퍼에서 차로를 따라 d m (CARLA 차 위치는 차체 가운데라 반 길이를 더함)"""
        wp = self.ego_wp()
        if wp is None:
            return None
        e = self.ego()
        half = e.bounding_box.extent.x if e is not None else 3.0
        nx = wp.next(max(1.0, d + half))
        return nx[0] if nx else None

    def opposite(self, wp):
        """맞은편 방향 차로 (왼쪽으로 건너가며 방향이 반대인 첫 차로)"""
        w = wp.get_left_lane()
        for _ in range(4):
            if w is None:
                return None
            if w.lane_type == carla.LaneType.Driving and w.lane_id * wp.lane_id < 0:
                return w
            w = w.get_left_lane()
        return None

    @staticmethod
    def lane_path(wp, length, step=1.0):
        path = [wp]
        while len(path) * step < length:
            nx = path[-1].next(step)
            if not nx:
                break
            path.append(nx[0])
        return path

    # ---------- 만들기 ----------
    def bp(self, names, role):
        for n in names:
            found = self.bps.filter(n)
            if found:
                b = found[0]
                if b.has_attribute("role_name"):
                    b.set_attribute("role_name", role)
                if b.has_attribute("is_invincible"):
                    b.set_attribute("is_invincible", "false")
                return b
        return None

    def spawn(self, names, role, tf):
        b = self.bp(names, role)
        if b is None:
            return None
        return self.world.try_spawn_actor(b, tf)

    def keep(self, name, actors, mover=None):
        with self.lock:
            it = {"id": self.next_id, "name": name, "actors": actors, "mover": mover}
            self.next_id += 1
            self.items.append(it)
        return it

    def add(self, kind, d=30.0, v=1.4, side=4.0, auto=True):
        wp = self.ahead(d)
        if wp is None:
            return "자차(ego_vehicle)나 앞 차로를 못 찾음"
        tf = wp.transform
        CAR = ["vehicle.tesla.model3", "vehicle.audi.a2", "vehicle.*"]
        if kind in ("car_stopped", "car_stopped_opp", "car_parked"):
            w = self.opposite(wp) if kind == "car_stopped_opp" else wp
            if w is None:
                return "맞은편 차로를 못 찾음 (일방통행 길?)"
            loc = w.transform.location + carla.Location(z=0.3)
            if kind == "car_parked":                # 차로 오른쪽 끝에 붙여 세움 -> Autoware 가 '길가 주차'로 보고 비켜 갈 수 있음
                r = w.transform.get_right_vector()
                k = max(0.6, w.lane_width / 2 - 1.0)
                loc = loc + carla.Location(x=r.x * k, y=r.y * k)
            t = carla.Transform(loc, w.transform.rotation)
            a = self.spawn(CAR, "scenario_obstacle", t)
            if a is None:
                return "자리에 다른 것이 있어 못 넣음 (거리를 바꿔 보세요)"
            a.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
            it = self.keep({"car_stopped": "선 차", "car_stopped_opp": "선 차 (맞은편 차로)", "car_parked": "길가에 세운 차"}[kind], [a])
            return f"#{it['id']} {it['name']}: 자차 앞 {d:.0f} m (road {w.road_id} lane {w.lane_id})"
        if kind in ("car_lead", "car_oncoming"):
            if kind == "car_lead":
                path = self.lane_path(wp, 400.0)
                name, speed = "앞에서 가는 차", v if v > 2 else 3.0
            else:
                o = self.opposite(wp)
                if o is None:
                    return "맞은편 차로를 못 찾음 (일방통행 길?)"
                path = self.lane_path(o, max(40.0, d + 40.0))
                name, speed = "맞은편에서 오는 차", max(0.5, v if v > 2 else 4.0)
            t = carla.Transform(path[0].transform.location + carla.Location(z=0.5), path[0].transform.rotation)
            a = self.spawn(CAR, "scenario_mover", t)
            if a is None:
                return "자리에 다른 것이 있어 못 넣음 (거리를 바꿔 보세요)"
            a.set_simulate_physics(True)
            a.enable_constant_velocity(carla.Vector3D(speed, 0.0, 0.0))     # 인지 쪽 속도 값용 (위치는 아래 loop 가 맞춤)
            it = self.keep(name, [a], {"path": path, "s": 0.0, "v": speed, "auto": auto})
            return f"#{it['id']} {name}: 자차 앞 {d:.0f} m 에서 {speed * 3.6:.0f} km/h"
        if kind in ("bike_stand", "bike_lead"):
            # CARLA 0.9.15 에 킥보드가 없어 자전거로 대신함 (인지 종류 BICYCLE, 정답 인지는 35 m 안에서 잡음)
            BIKE = ["vehicle.bh.crossbike", "vehicle.diamondback.century", "vehicle.gazelle.omafiets"]
            r = tf.get_right_vector()
            k = max(0.5, wp.lane_width / 2 - 0.8)               # 차로 오른쪽으로 붙임 (킥보드는 보통 길가로 감)
            if kind == "bike_stand":
                loc = tf.location + carla.Location(x=r.x * k, y=r.y * k, z=0.3)
                a = self.spawn(BIKE, "scenario_bike", carla.Transform(loc, tf.rotation))
                if a is None:
                    return "자리에 다른 것이 있어 못 넣음 (거리를 바꿔 보세요)"
                a.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
                it = self.keep("서 있는 킥보드(자전거)", [a])
                return f"#{it['id']} 킥보드(자전거): 자차 앞 {d:.0f} m 차로 오른쪽에 서 있음"
            path = self.lane_path(wp, 400.0)
            speed = v if v > 1.5 else 3.0
            t0 = carla.Transform(path[0].transform.location + carla.Location(x=r.x * k, y=r.y * k, z=0.5), path[0].transform.rotation)
            a = self.spawn(BIKE, "scenario_bike", t0)
            if a is None:
                return "자리에 다른 것이 있어 못 넣음 (거리를 바꿔 보세요)"
            a.enable_constant_velocity(carla.Vector3D(speed, 0.0, 0.0))
            it = self.keep("앞에 가는 킥보드(자전거)", [a], {"path": path, "s": 0.0, "v": speed, "auto": auto, "off": k})
            return f"#{it['id']} 킥보드(자전거): 자차 앞 {d:.0f} m 에서 같은 방향 {speed * 3.6:.0f} km/h, 차로 오른쪽"
        if kind in ("ped_cross_r", "ped_cross_l", "ped_stand"):
            r = tf.get_right_vector()
            sgn = 1.0 if kind == "ped_cross_r" else -1.0
            off = 0.0 if kind == "ped_stand" else sgn * side
            loc = tf.location + carla.Location(x=r.x * off, y=r.y * off, z=1.0)
            a = self.spawn(["walker.pedestrian.0001", "walker.pedestrian.*"], "scenario_walker", carla.Transform(loc, tf.rotation))
            if a is None:
                return "자리에 다른 것이 있어 못 넣음 (거리를 바꿔 보세요)"
            if kind == "ped_stand":
                it = self.keep("차로에 선 보행자", [a])
                return f"#{it['id']} 보행자: 자차 앞 {d:.0f} m 차로 가운데에 서 있음"
            dirv = carla.Vector3D(-sgn * r.x, -sgn * r.y, 0.0)
            a.apply_control(carla.WalkerControl(direction=dirv, speed=max(0.2, v)))
            it = self.keep("건너는 보행자 (" + ("오른쪽" if sgn > 0 else "왼쪽") + "에서)", [a],
                           {"walk": True, "start": loc, "far": 2 * side, "auto": auto, "done_t": None})
            return f"#{it['id']} 보행자: 자차 앞 {d:.0f} m, {'오른쪽' if sgn > 0 else '왼쪽'} {side:.0f} m 에서 {v * 3.6:.0f} km/h 로 건넘"
        if kind in ("cone", "box", "cones3"):
            names = (["static.prop.trafficcone01", "static.prop.constructioncone", "static.prop.trafficcone02"]
                     if kind != "box" else ["static.prop.box01", "static.prop.box02", "static.prop.cardboardbox"])
            r = tf.get_right_vector()
            offs = [0.0] if kind != "cones3" else [-1.1, 0.0, 1.1]
            acts = []
            for o in offs:
                loc = tf.location + carla.Location(x=r.x * o, y=r.y * o, z=0.1)
                a = self.spawn(names, "obstacle", carla.Transform(loc, tf.rotation))     # role obstacle 이어야 gt_objects2 가 잡음
                if a is not None:
                    acts.append(a)
            if not acts:
                return "소품을 못 넣음 (이 CARLA 에 콘·상자 소품이 없거나 자리가 막힘)"
            it = self.keep({"cone": "콘", "box": "상자", "cones3": "콘 3개"}[kind], acts)
            return f"#{it['id']} {it['name']}: 자차 앞 {d:.0f} m (소품은 인지가 12.5 m 안에서만 잡음)"
        return "모르는 종류"

    # ---------- 빼기 ----------
    def destroy(self, it):
        for a in it["actors"]:
            try:
                if a.is_alive:
                    a.destroy()
            except Exception:
                pass

    def remove(self, which):
        with self.lock:
            if which == "all":
                n = len(self.items)
                for it in self.items:
                    self.destroy(it)
                self.items = []
                return f"전부 뺌 ({n}개)"
            if which == "last":
                if not self.items:
                    return "뺄 것 없음"
                it = self.items.pop()
            else:
                it = next((x for x in self.items if x["id"] == int(which)), None)
                if it is None:
                    return f"#{which} 없음"
                self.items.remove(it)
            self.destroy(it)
            return f"#{it['id']} {it['name']} 뺌"

    # ---------- 움직이는 것 ----------
    def loop(self):
        while True:
            try:
                snap = self.world.wait_for_tick(10.0)
            except Exception:
                time.sleep(0.5)
                continue
            t = snap.timestamp.elapsed_seconds
            dt = 0.0 if self.t_prev is None else max(0.0, min(0.5, t - self.t_prev))
            self.t_prev = t
            gone = []
            with self.lock:
                for it in self.items:
                    mv = it["mover"]
                    if not mv:
                        continue
                    a = it["actors"][0]
                    if not a.is_alive:
                        gone.append(it)
                        continue
                    if mv.get("walk"):
                        if a.get_location().distance(mv["start"]) >= mv["far"]:
                            if mv["done_t"] is None:
                                a.apply_control(carla.WalkerControl(speed=0.0))       # 다 건넘 -> 섬
                                mv["done_t"] = t
                            elif mv["auto"] and t - mv["done_t"] > 5.0:
                                gone.append(it)
                        continue
                    mv["s"] += mv["v"] * dt
                    i = int(mv["s"])
                    if i >= len(mv["path"]) - 1:
                        if mv["auto"]:
                            gone.append(it)
                        else:
                            a.disable_constant_velocity()
                            a.apply_control(carla.VehicleControl(hand_brake=True, brake=1.0))
                            it["mover"] = None
                        continue
                    w = mv["path"][i].transform
                    k = mv.get("off", 0.0)
                    rv = w.get_right_vector() if k else None
                    loc = w.location + (carla.Location(x=rv.x * k, y=rv.y * k, z=0.1) if k else carla.Location(z=0.1))
                    a.set_transform(carla.Transform(loc, w.rotation))          # 차로 따라감 (킥보드는 오른쪽으로 붙어서)
                for it in gone:
                    self.destroy(it)
                    if it in self.items:
                        self.items.remove(it)

    def listing(self):
        e = self.ego()
        out = {"ego": None, "items": []}
        if e is not None:
            v = e.get_velocity()
            out["ego"] = {"speed": math.hypot(v.x, v.y)}
        with self.lock:
            for it in self.items:
                a = it["actors"][0]
                alive = a.is_alive
                gap = e.get_location().distance(a.get_location()) if (e is not None and alive) else None
                sp = it["mover"]["v"] if it["mover"] and not it["mover"].get("walk") else 0.0
                if it["mover"] and it["mover"].get("walk") and it["mover"]["done_t"] is None:
                    sp = 1.4
                out["items"].append({"id": it["id"], "name": it["name"], "gap": gap, "speed": sp})
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="localhost")
    ap.add_argument("--carla-port", type=int, default=2000)
    ap.add_argument("--port", type=int, default=8770)
    ap.add_argument("--bind", default="127.0.0.1", help="휴대폰 등에서 누르려면 0.0.0.0")
    a = ap.parse_args()
    sc = Scene(a.host, a.carla_port)

    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, body, ctype="application/json; charset=utf-8"):
            b = body if isinstance(body, bytes) else body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(b)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")      # 버튼 패널(다른 포트)에서 바로 부르게
            self.end_headers()
            self.wfile.write(b)

        def do_OPTIONS(self):                       # 버튼 패널의 POST(JSON) 사전 확인
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")
            self.send_header("Access-Control-Max-Age", "600")
            self.end_headers()

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send(200, PAGE, "text/html; charset=utf-8")
            elif self.path.startswith("/api/list"):
                self.send(200, json.dumps(sc.listing(), ensure_ascii=False))
            else:
                self.send(404, "{}")

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                body = {}
            try:
                if self.path == "/api/add":
                    msg = sc.add(body.get("kind"), float(body.get("d", 30)), float(body.get("v", 1.4)),
                                 float(body.get("side", 4)), bool(body.get("auto", True)))
                elif self.path == "/api/remove":
                    msg = sc.remove(str(body.get("id", "last")))
                else:
                    return self.send(404, "{}")
            except Exception as e:                  # CARLA 오류도 패널에 보이게
                msg = f"오류: {e!r}"
            print(msg, flush=True)
            self.send(200, json.dumps({"msg": msg}, ensure_ascii=False))

    srv = ThreadingHTTPServer((a.bind, a.port), H)
    print(f"CARLA 장면 패널: http://localhost:{a.port}  (끄기 Ctrl+C, 넣은 것은 다 지움)", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        print(sc.remove("all"), flush=True)


if __name__ == "__main__":
    main()
