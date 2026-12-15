# 11/24 C1: scn_run_s93b.py 사본. 바꾼 것 셋(11/18 판단 7, 정의 scenarios_v5.json 의 깃발로 켬)
#  1) late_ok(F2·D1): 앞 시나리오가 끝났을 때 자리까지 approach 0.6 밑이면 93b 는 '다음 바퀴'로 미뤘음(구간 3~6 회차는 다음 바퀴가 없어 F2 가 31 m 에서 미뤄지고 D1 도 못 돎).
#     late_ok 이면 자리까지 late_min_m(기본 15 m) 이상 남았을 때 바로 놓음(jsonl 'late_spawn'). 그보다 가까우면 미룸
#  2) --no-next-lap: 미룬 시나리오를 다음 바퀴까지 기다리지 않고 'skip_no_lap' 으로 넘기고 다음 시나리오로(뒤 시나리오가 막히지 않게)
#  3) hold_after_trigger(B8): 정지 유지(hold_s) 셈을 물체 하나라도 트리거된 뒤에만 함. 트리거 전 정류장 정차를 '정지 유지'로 끝내던 것(93c B8) 막음
# 11/18: scn_run.py 사본. 바꾼 것 둘(결정 3, 11/18 1c)
#  1) 차·자전거 다리를 노선 좌표(ds, lat)에서 옮김. 옛 판은 지도 좌표 직선이라 굽은 길에서 차로를 벗어남(C1: 자전거가 노선 오른쪽 최대 10.5 m 밖으로 갔다 옆에서 다시 들어옴)
#  2) 셔틀이 서 있으면(v < 0.5 m/s, obstacle_stop is_moving_threshold_velocity 0.5) 물체가 셔틀 차체 상자 1.0 m 안으로 들어가지 않고 그 자리에서 기다림(B5·D4: 선 셔틀로 들어와 닿음)
#     기다린 틱은 jsonl 'hold_near' 사건으로 남김
"""11/16: 인지 시나리오 실행기(CARLA 클라이언트, .venv-carla python). 11/17 에서 처음 돌림(이 세션은 CARLA 없이 문법·모의 검사만).

목적
- Autoware 가 자차(role ego_vehicle)를 순환 노선으로 모는 동안, 정의 파일(scenarios_v1.json)의 시나리오를 번호 순서대로 자리마다 냄
- 시나리오 하나 = 자차가 자리 approach_m 앞에 오면 물체를 놓음 -> 트리거가 되면 다리(legs)를 따라 움직임 -> 자차가 지나가거나 시간이 다 되면 지움
- 매 틱(0.05 s) 자차·물체 자리·속도·앞 범퍼 간격·충돌을 CSV 로. 검출 여부는 Autoware 객체 기록(s90c_obj_log.py CSV)과 scn_eval.py 가 맞춤

구조
- Route(scn_geom): seg·s·lat <-> 지도 좌표. 자차 진행(seg, s)은 노선 캐시에 투영(거리 4 m·방향 60도 안, 앞 구간 우선)
- Mover: 물체 하나. 차·자전거는 물리 끄고 매 틱 set_transform(재현성), 보행자는 WalkerControl(방향·속도), 소품은 놓기만
- Scenario 상태: wait(접근) -> armed(놓음) -> run(트리거 뒤) -> done/skip/error. 하나가 실패해도 지우고 다음으로
- 출력 <out>/<tag>_<id>_<speed>.csv(틱), <out>/<tag>_runs.jsonl(시나리오마다 한 줄: 시각·상태·놓은 자리·bbox·충돌·오류)

사용
  python scn_run.py --defs scenarios_v1.json --ids B2,A1 --speed 15 --out <dir> --tag s93a
  python scn_run.py ... --free "seg=3,s=200,lat=-0.9,bp=static.prop.trafficcone01"            # 자유 배치(정적)
  python scn_run.py ... --free "x=512.0,y=790.0,bp=walker.pedestrian.0001,to_lat=4,speed=1.4,ttc=4"  # 지도 좌표(가장 가까운 노선 자리로)
  python scn_run.py ... --ahead 45 --ids B2    # 자리 대신 '지금 자차 앞 45 m'에 그 시나리오 물체 배치(같은 구간 안)
  --dry: CARLA 없이 자리·트리거·다리만 계산해 찍음
"""
import argparse, json, math, os, random, signal, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from scn_geom import Route

ap = argparse.ArgumentParser()
ap.add_argument("--defs", default=os.path.join(HERE, "scenarios_v1.json")); ap.add_argument("--ids", default="")
ap.add_argument("--speed", type=int, default=15, help="이 회차 셔틀 속도 km/h(기록·기준 고르기용. 속도 자체는 회차 스크립트가 정함)")
ap.add_argument("--out", default=os.path.join(HERE, "out")); ap.add_argument("--tag", default="scn")
ap.add_argument("--seed", type=int); ap.add_argument("--free"); ap.add_argument("--ahead", type=float)
ap.add_argument("--host", default="localhost"); ap.add_argument("--port", type=int, default=2000)
ap.add_argument("--max-wall", type=float, default=3600, help="실행기 전체 실제 시간 상한 s")
ap.add_argument("--dry", action="store_true"); ap.add_argument("--no-next-lap", action="store_true")
a = ap.parse_args()
D = json.load(open(a.defs)); base = os.path.dirname(os.path.abspath(a.defs)); DF = D["defaults"]
R = Route(os.path.normpath(os.path.join(base, D["map"]["route_cache"])))
OFF = {}; _acc = 0.0
for _k in sorted(R.S): OFF[_k] = _acc; _acc += R.length(_k)
LT = _acc     # 순환 한 줄 좌표: g = OFF[seg] + s, 한 바퀴 LT m. 구간 경계를 넘어 다가와도 거리를 바로 셈
SEED = a.seed if a.seed is not None else DF.get("seed", 92); random.seed(SEED)
os.makedirs(a.out, exist_ok=True)
JL = open(os.path.join(a.out, "%s_runs.jsonl" % a.tag), "a")


def jlog(**k):
    k["wall"] = round(time.time(), 3); JL.write(json.dumps(k, ensure_ascii=False) + "\n"); JL.flush()
    print("%s %s %s" % (k.get("id", "-"), k.get("ev", ""), k.get("msg", "")), flush=True)


def parse_free(txt):
    """자유 배치 한 줄 -> 시나리오 사전. 키: seg,s,lat 또는 x,y / bp / to_lat,to_ds,speed / ttc 또는 gap / name"""
    kv = dict(p.split("=", 1) for p in txt.split(","))
    if "x" in kv:
        x, y = float(kv["x"]), float(kv["y"]); best = None
        for k in R.S:
            s, lat = R.project(k, x, y); px, py, _ = R.at(k, s, lat)
            if best is None or abs(lat) < abs(best[2]): best = (k, s, lat)
        seg, s, lat = best
    else:
        seg, s, lat = int(kv["seg"]), float(kv["s"]), float(kv.get("lat", 0))
    o = {"name": kv.get("name", "free"), "bp": kv["bp"], "at": [0, lat], "yaw": float(kv.get("yaw", 0))}
    if "speed" in kv:
        o["legs"] = [{"to": [float(kv.get("to_ds", 0)), float(kv.get("to_lat", lat))], "speed": float(kv["speed"])}]
        o["trigger"] = {"type": "ego_ttc", "s": float(kv["ttc"])} if "ttc" in kv else {"type": "ego_gap", "m": float(kv.get("gap", 30))}
    return {"id": "FREE", "group": "free", "title": "자유 배치 " + txt, "site": {"seg": seg, "s": s}, "objects": [o],
            "expect": "-", "measure": ["first_det", "min_dist", "min_ttc", "stopped", "collision"], "pass": {"record_only": True}}


SC = {s["id"]: s for s in D["scenarios"]}


def expand(sid):
    """E1(회차 속성)·E2(날씨)처럼 다른 시나리오를 다시 쓰는 것을 펼침. 지대만 있는 것(E3·E4)은 회차 기록에서 셈(scn_eval)"""
    sc = SC[sid]
    if sc.get("reuse") and not sc.get("objects"):
        out = []
        for r in sc["reuse"]:
            x = dict(SC[r]); x["id"] = "%s-%s" % (sid, r); x["weather"] = sc.get("weather"); x["run_property"] = sc.get("run_property"); out.append(x)
        return out
    return [sc]


def with_lap(tok):
    """'B2@2' -> 바퀴 표시(기록용). 자리를 이미 지났거나 너무 가까우면 실행기가 다음 바퀴를 기다림"""
    i, _, lp = tok.partition("@"); return [dict(x, _lap=int(lp or 1)) for x in expand(i)]


plan = [dict(parse_free(a.free), _lap=1)] if a.free else [x for i in a.ids.split(",") if i for x in with_lap(i)]

if a.dry:
    for sc in plan:
        st = sc["site"]; print(sc["id"], sc["title"], "seg", st["seg"], "s", st["s"], "%.2f %.2f" % R.at(st["seg"], st["s"])[:2])
        for o in sc.get("objects", []):
            x, y, h = R.at(st["seg"], st["s"] + o["at"][0], o["at"][1])
            print("  ", o["name"], o["bp"], "at %.2f %.2f yaw %.0f" % (x, y, math.degrees(h) + o.get("yaw", 0)), "trigger", o.get("trigger"), "legs", len(o.get("legs", [])))
    sys.exit(0)

import carla
cl = carla.Client(a.host, a.port); cl.set_timeout(20); W = cl.get_world(); BL = W.get_blueprint_library()
STOP = [False]
signal.signal(signal.SIGINT, lambda *_: STOP.__setitem__(0, True)); signal.signal(signal.SIGTERM, lambda *_: STOP.__setitem__(0, True))


def ground(x, y, z0=0.0):
    try:
        g = W.ground_projection(carla.Location(x, -y, z0 + 3.0), 8.0)
        if g is not None: return g.location.z
    except Exception:
        pass
    return z0


GUARD = [None]   # 11/18: 셔틀이 서 있을 때 물체 다음 자리가 차체 1 m 안이면 True


def make_guard(ex, ey, eyaw, v, bb):
    """자차 상자(지도 좌표, 축 맞춤) 바깥 1.0 m 안이면 막음. 물체는 반 크기 원(상자 extent 큰 쪽)"""
    if v >= 0.5: return None
    c, sn = math.cos(eyaw), math.sin(eyaw)
    def g(x, y, m):
        dx, dy = x - ex, y - ey; lon = dx * c + dy * sn - bb.location.x; lat = -dx * sn + dy * c
        e = m.actor.bounding_box.extent; r = max(e.x, e.y)
        out = math.hypot(max(0.0, abs(lon) - bb.extent.x), max(0.0, abs(lat) - bb.extent.y)) - r
        return out < 1.0
    return g


class Mover:
    def __init__(s, sc, o):
        st = sc["site"]; s.o = o; s.name = o["name"]; s.seg = st["seg"]; s.s0 = st["s"]
        s.x, s.y, h = R.at(s.seg, s.s0 + o["at"][0], o["at"][1]); s.route_h = h
        s.legs = list(o.get("legs", [])); s.leg = 0; s.wait_until = None; s.v = 0.0; s.started = False; s.hits = []
        s.ds, s.lt = float(o["at"][0]), float(o["at"][1]); s.held = 0
        bp = BL.find(o["bp"]); s.kind = "walker" if o["bp"].startswith("walker.") else "vehicle" if o["bp"].startswith("vehicle.") else "prop"
        if bp.has_attribute("role_name"): bp.set_attribute("role_name", "obstacle" if s.kind == "prop" else "scn_%s_%s" % (sc["id"], s.name))
        if bp.has_attribute("is_invincible"): bp.set_attribute("is_invincible", "false")
        if s.legs and "to" in s.legs[0]:
            tx, ty, _ = R.at(s.seg, s.s0 + s.legs[0]["to"][0], s.legs[0]["to"][1]); s.h = math.atan2(ty - s.y, tx - s.x)
        else:
            s.h = h + math.radians(o.get("yaw", 0))
        s.z = ground(s.x, s.y)
        dz = {"walker": 1.0, "vehicle": 0.3, "prop": 0.05}[s.kind]
        s.actor = W.try_spawn_actor(bp, carla.Transform(carla.Location(s.x, -s.y, s.z + dz), carla.Rotation(yaw=-math.degrees(s.h))))
        if s.actor is None: raise RuntimeError("spawn 실패 %s %s (%.2f, %.2f)" % (s.name, o["bp"], s.x, s.y))
        if s.kind == "vehicle": s.actor.set_simulate_physics(False)
        s.col = W.spawn_actor(BL.find("sensor.other.collision"), carla.Transform(), attach_to=s.actor)
        s.col.listen(lambda e: s.hits.append((round(e.timestamp, 3), e.other_actor.type_id, e.other_actor.id)))

    def bbox(s):
        e = s.actor.bounding_box.extent; return [round(e.x * 2, 3), round(e.y * 2, 3), round(e.z * 2, 3)]

    def target(s):
        lg = s.legs[s.leg]; tx, ty, _ = R.at(s.seg, s.s0 + lg["to"][0], lg["to"][1]); return tx, ty, lg

    def step(s, dt, sim):
        """다리 하나씩. 차·자전거: 지도 좌표로 직접 옮김(물리 끔). 보행자: WalkerControl, 도착은 자리로 판정"""
        s.hold_now = False
        if not s.started or s.leg >= len(s.legs):
            if s.kind == "walker" and s.started: s.actor.apply_control(carla.WalkerControl(speed=0.0))
            return
        lg = s.legs[s.leg]
        if "wait" in lg:
            if s.wait_until is None: s.wait_until = sim + lg["wait"]; s.v = 0.0
            if s.kind == "walker": s.actor.apply_control(carla.WalkerControl(speed=0.0))
            if sim >= s.wait_until: s.wait_until = None; s.leg += 1
            return
        tx, ty, _ = s.target()
        if s.kind == "walker":
            l = s.actor.get_location(); s.x, s.y = l.x, -l.y
        dx, dy = tx - s.x, ty - s.y; d = math.hypot(dx, dy); vt = lg["speed"]
        if "decel" in lg: s.v = max(vt, s.v - lg["decel"] * dt)
        else: s.v = vt
        if s.kind == "walker":
            if d < 0.3: s.leg += 1; return
            if GUARD[0] is not None and GUARD[0](s.x + dx / d * 0.5, s.y + dy / d * 0.5, s):   # 0.5 m 앞(걷는 0.35 s)을 봄
                s.held += 1; s.hold_now = True; s.actor.apply_control(carla.WalkerControl(speed=0.0)); return
            s.actor.apply_control(carla.WalkerControl(direction=carla.Vector3D(dx / d, -dy / d, 0), speed=max(s.v, 0.0)))
            return
        if s.kind == "prop": s.leg += 1; return
        stepm = s.v * dt
        if s.v <= 0.0 and "decel" in lg:
            s.leg += 1; return                      # 급정지 끝: 그 자리에 섬(목표 점으로 건너뛰지 않음)
        # 11/18: 노선 좌표(ds, lat)에서 옮김
        tds, tlt = float(lg["to"][0]), float(lg["to"][1]); ddd, dll = tds - s.ds, tlt - s.lt; dd = math.hypot(ddd, dll)
        if dd <= max(stepm, 0.02): nds, nlt, nxt = tds, tlt, True
        else: nds, nlt, nxt = s.ds + ddd / dd * stepm, s.lt + dll / dd * stepm, False
        nx, ny, rh = R.at(s.seg, s.s0 + nds, nlt)
        if GUARD[0] is not None and GUARD[0](nx, ny, s): s.held += 1; s.hold_now = True; return
        s.ds, s.lt, s.x, s.y = nds, nlt, nx, ny
        if dd > 1e-6: s.h = rh + math.atan2(dll, ddd)
        if nxt: s.leg += 1
        s.actor.set_transform(carla.Transform(carla.Location(s.x, -s.y, s.z), carla.Rotation(yaw=-math.degrees(s.h))))

    def destroy(s):
        for x in (s.col, s.actor):
            try:
                if x.type_id.startswith("sensor"): x.stop()
                x.destroy()
            except Exception as ex:
                print("destroy", ex)


class Ego:
    """자차 진행 seg·s. 노선 캐시 투영, 앞 구간 우선(구간 5·6 이 같은 교차로를 지남)"""
    def __init__(s, actor):
        s.a = actor; bb = actor.bounding_box; s.front = bb.location.x + bb.extent.x; s.half_w = bb.extent.y; s.seg = None; s.s = None
        s.col_hits = []; s.col = W.spawn_actor(BL.find("sensor.other.collision"), carla.Transform(), attach_to=actor)
        s.col.listen(lambda e: s.col_hits.append((round(e.timestamp, 3), e.other_actor.type_id, e.other_actor.id)))

    def update(s, x, y, yaw):
        cands = [s.seg] if s.seg else []
        if s.seg: cands.append(s.seg % 6 + 1)
        cands += [k for k in R.S if k not in cands]
        for k in cands:
            ss, lat, dd = R.project3(k, x, y)
            if dd > 4.0: continue
            _, _, h = R.at(k, ss)
            if abs((h - yaw + math.pi) % (2 * math.pi) - math.pi) > math.radians(60): continue
            if s.seg == k and s.s is not None and ss < s.s - 30: continue   # 같은 구간 뒤로 크게 튀면 버림
            s.seg, s.s = k, ss; return

    def front_s(s):
        return None if s.s is None else s.s + s.front

    def ahead(s, g):
        """한 줄 좌표 g 가 자차 앞 범퍼보다 몇 m 앞인지(뒤면 음수, -LT/2~LT/2)"""
        if s.s is None: return None
        d = (g - (OFF[s.seg] + s.s + s.front)) % LT
        return d if d <= LT / 2 else d - LT


def find_ego():
    while not STOP[0]:
        e = next((v for v in W.get_actors().filter("vehicle.*") if v.attributes.get("role_name") == "ego_vehicle"), None)
        if e is not None: return e
        time.sleep(1)


ego_actor = find_ego()
if ego_actor is None: sys.exit(1)
EGO = Ego(ego_actor)
jlog(ev="start", msg="ego %d seed %d plan %s speed %d defs %s map %s" % (ego_actor.id, SEED, [p["id"] for p in plan], a.speed, a.defs, D["map"]["label"]))
t_wall0 = time.time(); prev_v = None; weather0 = None

for sc in plan:
    if STOP[0] or time.time() - t_wall0 > a.max_wall: break
    sid = sc["id"]; st = dict(sc["site"])
    if sc.get("status", "").startswith("없음"): jlog(id=sid, ev="skip", msg="도구 없음(%s)" % sc["status"]); continue
    if sc.get("run_property"):
        need = sc["run_property"]; got = {k: os.environ.get(k) for k in need}
        if any(str(need[k]) != str(got[k]) for k in need): jlog(id=sid, ev="skip", msg="회차 속성 필요 %s (지금 %s). reuse %s 를 그 회차에서" % (need, got, sc.get("reuse"))); continue
    if not sc.get("objects"):
        jlog(id=sid, ev="skip", msg="물체 없음: 지대 %s 는 scn_eval 이 회차 기록(객체·자차)에서 셈" % sc.get("zones")); continue
    movers = []; csvf = None; status = "wait"; err = None; t_spawn = None; t_stop = None
    approach = sc.get("approach_m", DF["approach_m"]); timeout = sc.get("timeout_s", DF["timeout_s"])
    if a.ahead is not None:      # 지금 자차 앞에
        EGO.update(*(lambda t: (t.location.x, -t.location.y, -math.radians(t.rotation.yaw)))(ego_actor.get_transform()))
        if EGO.seg is None: jlog(id=sid, ev="error", msg="자차가 노선 위가 아님"); continue
        st = {"seg": EGO.seg, "s": EGO.front_s() + a.ahead}
        if st["s"] + 10 > R.length(EGO.seg): jlog(id=sid, ev="error", msg="구간 끝까지 %.0f m 뿐" % (R.length(EGO.seg) - EGO.front_s())); continue
        sc = dict(sc, site=st); approach = 1e9
    obj_max_ds = max([o["at"][0] for o in sc.get("objects", [])] + [lg["to"][0] for o in sc.get("objects", []) for lg in o.get("legs", []) if "to" in lg] + [0])
    path = os.path.join(a.out, "%s_%s_%d.csv" % (a.tag, sid, a.speed))
    site_g = OFF[st["seg"]] + st["s"]; min_ds = min([0.0] + [o["at"][0] for o in sc["objects"]]); need_far = False
    try:
        while not STOP[0]:
            if time.time() - t_wall0 > a.max_wall: raise RuntimeError("실행기 실제 시간 상한")
            snap = W.wait_for_tick(10); sim = snap.timestamp.elapsed_seconds; es = snap.find(ego_actor.id)
            if es is None: raise RuntimeError("자차 없어짐")
            tf = es.get_transform(); ex, ey, eyaw = tf.location.x, -tf.location.y, -math.radians(tf.rotation.yaw)
            v = es.get_velocity().length(); EGO.update(ex, ey, eyaw); fs = EGO.front_s()
            d_site = EGO.ahead(site_g + min_ds)
            if status == "wait":
                if d_site is None: continue
                if need_far:                      # 다음 바퀴: 자리에서 approach 넘게 멀어진 뒤 다시 기다림
                    if d_site > approach: need_far = False
                    continue
                if d_site <= approach:
                    if approach < 1e8 and d_site < 0.6 * approach:
                        if sc.get("late_ok") and d_site >= sc.get("late_min_m", 15.0):
                            jlog(id=sid, ev="late_spawn", msg="자리까지 %.0f m(approach 0.6 밑) -> late_ok 라 바로 놓음" % d_site)
                        elif a.no_next_lap:
                            status = "skip_no_lap"; jlog(id=sid, ev="skip_no_lap", msg="자리까지 %.0f m(approach 0.6 밑 또는 지남), 다음 바퀴 없음 -> 넘김" % d_site); break
                        else:
                            need_far = True; jlog(id=sid, ev="lap", msg="자리까지 %.0f m(approach 0.6 밑 또는 지남) -> 다음 바퀴에" % d_site); continue
                    for o in sc["objects"]: movers.append(Mover(sc, o))
                    if sc.get("weather"):
                        weather0 = W.get_weather(); wt = W.get_weather(); wt.sun_altitude_angle = sc["weather"]["sun_altitude_angle"]; W.set_weather(wt)
                    t_spawn = sim; status = "armed"; csvf = open(path, "w")
                    csvf.write("frame,sim,state,ego_x,ego_y,ego_yaw,ego_v,ego_seg,ego_s,throttle,brake,steer,ego_hits,obj,ox,oy,oyaw,ov,gap,lat,box,obj_hits,trig\n")
                    jlog(id=sid, ev="spawn", msg="seg %d s %.1f 자리까지 %.1f m" % (st["seg"], st["s"], d_site), objs=[dict(name=m.name, bp=m.o["bp"], role=m.o.get("role", "target"), x=round(m.x, 2), y=round(m.y, 2), bbox=m.bbox(), actor=m.actor.id) for m in movers])
                continue
            # armed / run
            ctl = ego_actor.get_control(); dt = 0.05
            GUARD[0] = make_guard(ex, ey, eyaw, v, EGO.a.bounding_box)
            fwd = (math.cos(eyaw), math.sin(eyaw))
            for m in movers:
                tg = m.o.get("trigger")
                if not m.started and m.legs:
                    go = False
                    if tg is None or tg["type"] == "time": go = sim - t_spawn >= (tg or {}).get("after", 0)
                    elif d_site is not None:
                        gap_s = EGO.ahead(site_g + m.o["at"][0])
                        if tg["type"] == "ego_gap": go = gap_s <= tg["m"]
                        elif tg["type"] == "ego_ttc": go = gap_s / max(v, 0.1) <= tg["s"] or gap_s < 8.0
                    if tg and tg["type"] == "ego_stopped":
                        m._stopt = (m.__dict__.get("_stopt") or sim) if v < 0.05 and fs is not None and d_site is not None and abs(EGO.ahead(site_g)) <= tg["near_m"] else None
                        go = m._stopt is not None and sim - m._stopt >= tg["after"]
                    if go: m.started = True; status = "run"; jlog(id=sid, ev="trigger", msg="%s sim %.2f ego v %.2f front_s %s" % (m.name, sim, v, None if fs is None else round(fs, 1)))
                m.step(dt, sim)
                ms = snap.find(m.actor.id); ml = ms.get_transform() if ms else m.actor.get_transform()
                ox, oy = ml.location.x, -ml.location.y; ov = ms.get_velocity().length() if ms else 0.0
                bb = EGO.a.bounding_box; dxp, dyp = ox - ex, oy - ey
                lon = dxp * fwd[0] + dyp * fwd[1] - bb.location.x; lat = -dxp * fwd[1] + dyp * fwd[0]
                oe = m.actor.bounding_box.extent; ry = -math.radians(ml.rotation.yaw) - eyaw   # 물체 상자를 자차 축으로 돌린 반 크기
                hx = abs(oe.x * math.cos(ry)) + abs(oe.y * math.sin(ry)); hy = abs(oe.x * math.sin(ry)) + abs(oe.y * math.cos(ry))
                gap = lon - bb.extent.x - hx            # 앞 범퍼에서 물체 상자 뒷면까지(진행 방향)
                box = math.hypot(max(0.0, abs(lon) - bb.extent.x - hx), max(0.0, abs(lat) - bb.extent.y - hy))
                csvf.write("%d,%.3f,%s,%.3f,%.3f,%.4f,%.3f,%s,%s,%.3f,%.3f,%.3f,%d,%s,%.3f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%d,%d\n" % (
                    snap.frame, sim, status, ex, ey, eyaw, v, EGO.seg, "" if EGO.s is None else "%.2f" % EGO.s, ctl.throttle, ctl.brake, ctl.steer,
                    len(EGO.col_hits), m.name, ox, oy, -math.radians(ml.rotation.yaw), ov, gap, lat, box, len(m.hits), int(m.started)))
            pe = EGO.ahead(site_g + obj_max_ds + DF["end_after_pass_m"]); passed = pe is not None and pe < 0 and sim - t_spawn > 3
            legs_done = all((not m.legs) or m.leg >= len(m.legs) for m in movers)
            if passed and (legs_done or any(m.kind != "walker" for m in movers) or not any(m.started for m in movers)): status = "done"; break
            # 정지 유지: 자차가 hold_s 넘게 서 있으면 '정지 유지'로 끝내고 물체를 치움(회차 구간 감시 STOPSEC 30 s 에 걸리지 않게)
            if v < 0.05: t_stop = t_stop if t_stop is not None else sim
            else: t_stop = None
            if t_stop is not None and (not sc.get("hold_after_trigger") or any(m.started for m in movers)) and sim - t_stop >= sc.get("hold_s", DF.get("hold_s", 15)) and not any(m.kind == "walker" and m.started and m.leg < len(m.legs) and not m.__dict__.get("hold_now") for m in movers):   # 11/18: 1 m 앞에서 기다리는 보행자는 정지 유지를 막지 않음
                status = "hold"; break
            if sim - t_spawn > timeout: status = "timeout"; break
    except Exception as ex:
        status = "error"; err = "%s: %s" % (type(ex).__name__, ex)
    finally:
        hits = {m.name: m.hits[:5] for m in movers}
        held = {m.name: m.held for m in movers if m.held}
        if held: jlog(id=sid, ev="hold_near", msg="셔틀 정지 중 1 m 앞에서 기다린 틱 %s" % held, held=held)
        for m in movers: m.destroy()
        if weather0 is not None:
            try: W.set_weather(weather0)
            except Exception: pass
            weather0 = None
        if csvf: csvf.close()
        jlog(id=sid, ev="end", msg="%s %s" % (status, err or ""), status=status, err=err, csv=path if csvf else None, hits=hits, ego_hits=EGO.col_hits[-5:],
             speed=a.speed, seed=SEED, weather=sc.get("weather"), rain=os.environ.get("RAIN"))
        for _ in range(3):
            try: W.wait_for_tick(5)
            except Exception: break

try:
    EGO.col.stop(); EGO.col.destroy()
except Exception:
    pass
jlog(ev="finish", msg="plan %d" % len(plan))
