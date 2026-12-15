#!/usr/bin/env python3
"""12/14 c4: 직접 돌아다니기(방향키). integration/docs/tools/s96c_walk_mode.py 사본에서 시작(원본은 그대로). Autoware 없이 CARLA 만
바꾼 것(s96c 대비)
- 모드 셋, Tab 으로 바꿈: 운전(기본) / 걷기 / 하늘. F 는 s96c 처럼 하늘 켬/끔
- 운전: 스프린터(vehicle.mercedes.sprinter, role_name=explore)를 정문 출발 자리에. 자리는 동결 순환 구간 파일
  integration/config/s90e_seg_L.txt 1줄의 SPAWN_OVR(CARLA 좌표 x,y,z,roll,pitch,yaw)를 읽음
  ↑ 가속, ↓ 브레이크(멈춘 뒤 계속 누르면 후진), ←/→ 조향(누르는 동안 서서히, 떼면 서서히 돌아옴), Space 손브레이크. W/S/A/D 도 같은 뜻
  --vmax(기본 30 km/h) 넘으면 가속을 끊음. 카메라는 뒤 위 3인칭(chase_cam_c2 값 뒤 9 m·위 4 m·숙임 -14), V = 운전석 시점
- 걷기·하늘: s96c 동작 + 방향키(↑↓ 앞뒤, ←→ 고개 돌리기), 하늘은 PgUp/PgDn(또는 Q/E) 위아래. 걷기 1·3인칭은 V(s96c 의 1·3 키는 정류장 이동으로 씀)
  마우스 고개는 오른쪽 단추를 누른 채(s96c 는 마우스를 늘 잡았음. 발표 중 마우스가 갇히지 않게)
- 공통: 1~6 노선 정류장 6곳(동결 순환 노선 circulation_v33k_r1_sprinter.yaml 의 차례, 자리는 정류장 v4 shuttle_platforms_v33k_r1_sprinter.yaml
  의 base_link_goal), R 정문 출발 자리, M 작은 지도, H 키 도움말(처음 5 s 켜짐), P 화면 저장, Esc 끝
- 덧그림: s96c 것(가까운 건물 이름·번호 띠, 정류장, 작은 지도, OSM 표기) + 운전 모드 속도 + 배터리 %
- 시작 전 확인: 다른 클라이언트가 틱을 돌리는 중(동기 모드이고 1 s 사이 프레임이 오름)이거나 role_name=ego_vehicle 이 있거나
  컨테이너 i1_aw 가 떠 있으면 경고만 하고 안 띄움(종료 코드 3)
- 틱 간격: 0.05 s 로 시작, 2 s 마다 지난 2 s 벽시계 프레임 간격에 맞춰 0.03~0.10 s 로 고침(FPS 가 낮아도 차 빠르기가 벽시계와 비슷하게)
- 부딪힘: 충돌 센서로 세기만 함(프로그램은 안 죽음). 끝날 때 이 도구가 만든 actor 만 지우고 동기 설정을 되돌림
- 기록: --log CSV(0.5 s 마다 벽시계·FPS·모드·자리·속도·배터리 %·전력 W·AC·틱 간격·부딪힘 수), 끝에 JSON 한 줄
  (FPS 평균·1 s 최저(s104 와 같은 셈)·끊김 수(프레임 간격 0.25 s 넘음)·배터리 시작·끝 %)
- --selftest: 창을 띄운 채 정해진 키 입력을 60 s 흉내(운전 40 s: 가속·좌우 조향·브레이크·후진·R·숫자 이동·V, 걷기 10 s, 하늘 10 s)
- 창: --res(카메라 해상도, 기본 1280x720) x --scale(창만 키움, chase_cam_c2 와 같은 식)
사용: .venv-carla/bin/python docs/demo/tools_c4/explore_c4.py [--vmax 30] [--res 1280x720] [--scale 1] [--log f.csv] [--selftest]
지도 좌표(x, y) = CARLA (x, -y), 지도 방위(북 0 시계) = CARLA yaw + 90. 데이터 (c) OpenStreetMap contributors, ODbL 1.0"""
import argparse, json, math, os, queue, re, signal, subprocess, sys, time
from pathlib import Path
import numpy as np
import carla
C = Path.home() / "campus_mobility_sim"
ap = argparse.ArgumentParser()
ap.add_argument("--tag", default="explore"); ap.add_argument("--pp", default=""); ap.add_argument("--res", default="1280x720"); ap.add_argument("--scale", type=float, default=1.0)
ap.add_argument("--fov", type=float, default=90); ap.add_argument("--vmax", type=float, default=30.0); ap.add_argument("--log", default="")
ap.add_argument("--shots", default=str(C / "integration/logs/s112/explore_shots")); ap.add_argument("--selftest", action="store_true")
ap.add_argument("--selftest-s", type=float, default=60.0); ap.add_argument("--mode", default="drive", choices=["drive", "walk", "sky"])
ap.add_argument("--host", default="localhost"); ap.add_argument("--port", type=int, default=2000)
ap.add_argument("--seg-file", default=str(C / "integration/config/s90e_seg_L.txt"))
ap.add_argument("--route", default=str(C / "map/data/routes/circulation_v33k_r1_sprinter.yaml"))
ap.add_argument("--platforms", default=str(C / "map/data/shuttle_platforms_v33k_r1_sprinter.yaml"))
a = ap.parse_args()
import pygame
RW, RH = map(int, a.res.split("x")); SC = max(0.5, a.scale); WW, WH = int(RW * SC), int(RH * SC); FS_ = WH / 720.0
RES = dict(tag=a.tag, res=a.res, scale=SC, vmax=a.vmax, selftest=a.selftest)
def out(d): print(json.dumps(d, ensure_ascii=False), flush=True)
# ---- 전원(읽기만)
BAT = Path("/sys/class/power_supply/BAT0"); ADP = Path("/sys/class/power_supply/ADP1")
def rd(p):
    try: return p.read_text().strip()
    except Exception: return ""
def power():
    cap = rd(BAT / "capacity"); pw = rd(BAT / "power_now"); st = rd(BAT / "status"); ac = rd(ADP / "online")
    return (int(cap) if cap.isdigit() else None), (round(int(pw) / 1e6, 2) if pw.isdigit() else None), st, ac
# ---- 자리 자료(동결 파일에서 읽음, 좌표 하드코딩 안 함)
def spawn_from_seg(fn):
    m = re.search(r"SPAWN_OVR=([-0-9.]+),([-0-9.]+),([-0-9.]+),([-0-9.]+),([-0-9.]+),([-0-9.]+)", Path(fn).read_text())
    if not m: raise SystemExit(f"SPAWN_OVR 못 찾음: {fn}")
    return [float(v) for v in m.groups()]   # CARLA x,y,z,roll,pitch,yaw
def mini_yaml_list(fn, key):
    """'- key: v' 로 시작하는 항목 목록. 항목 안 '  k: v' 와 '  blk:' 아래 '    k: v' 만 읽음(venv 에 yaml 없음)"""
    rows = []; cur = None; blk = None
    for ln in Path(fn).read_text().splitlines():
        m = re.match(r"^- (\w+): *(.*)$", ln)
        if m:
            cur = {m.group(1): m.group(2).strip()} if m.group(1) == key else None; blk = None
            if cur is not None: rows.append(cur)
            continue
        if cur is None: continue
        if re.match(r"^\S", ln): cur = None; continue
        m = re.match(r"^  (\w+): *(.*)$", ln)
        if m:
            if m.group(2).strip() == "": blk = m.group(1); cur[blk] = {}
            else: cur[m.group(1)] = m.group(2).strip(); blk = None
            continue
        m = re.match(r"^    (\w+): *(.*)$", ln)
        if m and blk: cur[blk][m.group(1)] = m.group(2).strip()
    return rows
SPAWN = spawn_from_seg(a.seg_file)
ROUTE = mini_yaml_list(a.route, "platform"); PLAT = {r["id"]: r for r in mini_yaml_list(a.platforms, "id")}
STOP6 = []   # (번호 이름, 지도 x, y, 지도 yaw 도)
for r in ROUTE:
    g = PLAT[r["platform"]]["base_link_goal"]; STOP6.append((r["name"], float(g["x"]), float(g["y"]), float(g["yaw_deg"])))
assert len(STOP6) == 6, f"노선 정류장 {len(STOP6)}곳"
RES.update(spawn=SPAWN, stops=[s[0] for s in STOP6])
# ---- 덧그림 자료: OSM 건물(이름), 정류장(s96c 그대로)
sys.path.insert(0, str(C / "map/scripts"))
import s72_common as K
from shapely.geometry import Point, Polygon
BLD = []; BNUM = {}
for r_ in json.loads((C / "map/data/layers_v415/buildings_list_s94.json").read_text())["rows"]: BNUM[r_["way_id"]] = r_
for w_, p, tg in K.osm_ways(lambda tg: "building" in tg):
    if len(p) >= 4:
        P = Polygon(p).buffer(0)
        if P.geom_type == "Polygon":
            r_ = BNUM.get(w_, {}); BLD.append((P, tg.get("name"), [tuple(q) for q in P.exterior.coords], r_.get("number", ""), w_))
def here_buildings(P0, rng=30.0, k=2):
    c = []
    for P, n, _, num, w_ in BLD:
        if not (n or num): continue
        d = P.distance(P0)
        if d <= rng: c.append((num, n or "", d, d == 0.0))
    c.sort(key=lambda z: (not z[3], not z[0], z[2])); return c[:k]
STOPS = [(s[0], s[1], s[2]) for s in STOP6]
# ---- CARLA: 시작 전 확인
cl = carla.Client(a.host, a.port); cl.set_timeout(30); W = cl.get_world(); BL = W.get_blueprint_library(); MP = W.get_map()
def refuse(why):
    print(f"경고: {why}. 띄우지 않음(① 이 끝나 Autoware 를 내린 뒤 다시)", flush=True); RES.update(refused=why); out(RES); sys.exit(3)
ego = [v.id for v in W.get_actors().filter("vehicle.*") if v.attributes.get("role_name") == "ego_vehicle"]
if ego: refuse(f"ego_vehicle 남아 있음(actor {ego})")
try:
    dn = subprocess.run(["docker", "ps", "--format", "{{.Names}}"], capture_output=True, text=True, timeout=8).stdout.split()
    if "i1_aw" in dn: refuse("Autoware 컨테이너 i1_aw 떠 있음")
except Exception: pass
orig = W.get_settings()
if orig.synchronous_mode:
    f0 = W.get_snapshot().frame; time.sleep(1.2); f1 = W.get_snapshot().frame
    if f1 != f0: refuse(f"다른 클라이언트가 틱을 돌리는 중(1.2 s 사이 프레임 {f0} -> {f1})")
DT = 0.05
s_ = W.get_settings(); s_.synchronous_mode = True; s_.fixed_delta_seconds = DT; W.apply_settings(s_)
MADE = []   # 이 도구가 만든 actor
def ground_z(x, y, ref=None):
    """도로면 높이: waypoint(도로 위면), 아니면 ray(ref+3 m 밑 맞은 점 중 가장 높은 것)"""
    loc = carla.Location(x, -y, 0.0 if ref is None else ref)
    wp = MP.get_waypoint(loc, project_to_road=False)
    if wp is not None and wp.transform.location.distance(carla.Location(x, -y, wp.transform.location.z)) < 3.0: return wp.transform.location.z
    top = (ref if ref is not None else 0.0) + 3.0
    hits = W.cast_ray(carla.Location(x, -y, top + 30.0), carla.Location(x, -y, top - 40.0))
    zs = [h.location.z for h in hits if h.location.z < top]
    return max(zs) if zs else (ref or 0.0)
def finish_settings():
    try: W.apply_settings(orig)
    except Exception as e: print("설정 되돌림 실패", e, flush=True)
try:
    vbp = BL.find("vehicle.mercedes.sprinter"); vbp.set_attribute("role_name", "explore")
    sx, sy, sz, sr, sp, syw = SPAWN
    def spawn_tf(): return carla.Transform(carla.Location(sx, sy, ground_z(sx, -sy, sz) + 0.5), carla.Rotation(roll=sr, pitch=sp, yaw=syw))
    veh = None
    for dz in (0.0, 0.5, 1.0):
        t_ = spawn_tf(); t_.location.z += dz; veh = W.try_spawn_actor(vbp, t_)
        if veh: break
    if veh is None: raise RuntimeError("스프린터 소환 실패(출발 자리 막힘)")
    MADE.append(veh)
    hits_ = [0]; last_hit = [0.0]
    col = W.spawn_actor(BL.find("sensor.other.collision"), carla.Transform(), attach_to=veh); MADE.append(col)
    raw_hits = [0]
    def on_col(ev):   # 4a 고침: 닿아 있는 동안 틱마다 와서(169번) 1 s 넘게 끊긴 뒤 다시 닿을 때만 한 번으로 셈. 틱마다 수는 raw_hits
        raw_hits[0] += 1; now_ = time.time()
        if now_ - last_hit[0] > 1.0: hits_[0] += 1
        last_hit[0] = now_
    col.listen(on_col)
    cbp = BL.find("sensor.camera.rgb"); cbp.set_attribute("image_size_x", str(RW)); cbp.set_attribute("image_size_y", str(RH)); cbp.set_attribute("fov", str(a.fov))
    for k, v in (json.loads(Path(a.pp).read_text()) if a.pp else {}).items():
        if not k.startswith("_") and cbp.has_attribute(k): cbp.set_attribute(k, str(v))
    cam = W.spawn_actor(cbp, spawn_tf()); MADE.append(cam)
except Exception as e:
    print("시작 실패:", e, flush=True)
    for x in reversed(MADE):
        try: x.destroy()
        except Exception: pass
    finish_settings(); RES.update(error=str(e)); out(RES); sys.exit(1)
Q = queue.Queue(maxsize=2)
def on_img(im):
    if Q.full():
        try: Q.get_nowait()
        except queue.Empty: pass
    Q.put(im)
cam.listen(on_img)
walker = [None]
# ---- 창
pygame.init(); pygame.font.init()
scr = pygame.display.set_mode((WW, WH)); pygame.display.set_caption("CBNU 캠퍼스 돌아다니기 (c4)")
FN = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
def font(sz): return pygame.font.Font(FN, max(10, int(sz * FS_))) if Path(FN).exists() else pygame.font.SysFont(None, int(sz * FS_ * 1.15))
FONT = font(18); FONT_S = font(12); FONT_B = font(30); FONT_V = font(40)
stop = [False]
signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True)); signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
# ---- 상태
mode = a.mode; view = "chase"; wview = "1"; show_map = True; show_help = True; help_until = time.time() + 5.0
yaw = (syw + 90.0) % 360; pitch = 0.0   # 걷기·하늘 지도 방위
fly = [sx, -sy, 30.0]; steer = 0.0; rev = False
def bearing_to_carla_yaw(b): return b - 90.0
def fwd(b): return math.sin(math.radians(b)), math.cos(math.radians(b))
Path(a.shots).mkdir(parents=True, exist_ok=True)
def save(tag):
    fn = Path(a.shots) / f"{a.tag}_{tag}_{int(time.time())}.png"; pygame.image.save(scr, str(fn)); return str(fn)
def veh_kmh():
    v = veh.get_velocity(); return 3.6 * math.hypot(v.x, v.y)
def fwd_speed():
    v = veh.get_velocity(); f = veh.get_transform().get_forward_vector(); return v.x * f.x + v.y * f.y
def put_vehicle(x, y, b):
    """지도 x, y, 방위 b 로 차를 옮김(멈춘 채)"""
    global steer, rev
    z = ground_z(x, y, veh.get_location().z) + 0.5
    veh.set_transform(carla.Transform(carla.Location(x, -y, z), carla.Rotation(yaw=bearing_to_carla_yaw(b))))
    veh.set_target_velocity(carla.Vector3D(0, 0, 0)); veh.set_target_angular_velocity(carla.Vector3D(0, 0, 0)); steer = 0.0; rev = False
def ensure_walker(x, y, b):
    """보행자가 없으면 만들고, 있으면 옮김(지도 x, y)"""
    z = ground_z(x, y, veh.get_location().z) + 1.0
    tf = carla.Transform(carla.Location(x, -y, z), carla.Rotation(yaw=bearing_to_carla_yaw(b)))
    if walker[0] is None:
        wbp = BL.find("walker.pedestrian.0001")
        if wbp.has_attribute("is_invincible"): wbp.set_attribute("is_invincible", "false")
        w_ = None
        for dz in (0.0, 0.8, 1.6):
            tf.location.z = z + dz; w_ = W.try_spawn_actor(wbp, tf)
            if w_: break
        if w_ is None: return False
        walker[0] = w_; MADE.append(w_)
    else: walker[0].set_transform(tf)
    return True
def side_point(x, y, b, d):
    """방위 b 기준 오른쪽 d m(지도 좌표)"""
    rx, ry = fwd(b + 90); return x + rx * d, y + ry * d
def goto(px, py, b, label):
    """지금 모드의 주인공을 (지도 px, py, 방위 b) 로. 걷기는 오른쪽(길가) 3.5 m, 하늘은 위 40 m"""
    global yaw, pitch
    if mode == "drive": put_vehicle(px, py, b)
    elif mode == "walk":
        wx, wy = side_point(px, py, b, 3.5)
        if not ensure_walker(wx, wy, b): note[0] = (f"{label}: 보행자 놓기 실패", time.time())
        yaw = b
    else: fly[0], fly[1], fly[2] = px, py, ground_z(px, py, veh.get_location().z) + 40.0; yaw = b; pitch = -40.0
    note[0] = (f"이동: {label}", time.time())
note = [("", 0.0)]
def set_mode(m):
    global mode, yaw, pitch
    if m == mode: return
    vt = veh.get_transform(); vb = (vt.rotation.yaw + 90.0) % 360; vx, vy = vt.location.x, -vt.location.y
    if m == "walk":
        src = (fly[0], fly[1]) if mode == "sky" else (vx, vy)
        wx, wy = side_point(src[0], src[1], vb, 3.0) if mode == "drive" else src
        if not ensure_walker(wx, wy, vb if mode == "drive" else yaw): note[0] = ("보행자 놓기 실패: 걷기 안 됨", time.time()); return
        if mode == "drive": yaw = vb
        pitch = 0.0
    elif m == "sky":
        if mode == "walk" and walker[0] is not None: wl = walker[0].get_location(); fly[:] = [wl.x, -wl.y, wl.z + 25.0]
        else: fly[:] = [vx, vy, vt.location.z + 25.0]; yaw = vb
        pitch = -40.0
    if walker[0] is not None and m != "walk": walker[0].apply_control(carla.WalkerControl(direction=carla.Vector3D(0, 0, 0), speed=0.0))
    mode = m; note[0] = ({"drive": "운전", "walk": "걷기", "sky": "하늘"}[m] + " 모드", time.time())
HELP = ["키(H 로 끔/켬)", "Tab  운전 / 걷기 / 하늘", "운전: ↑ 가속  ↓ 브레이크·후진  ←→ 조향", "        Space 손브레이크   V 운전석 시점",
        "걷기: ↑↓ 앞뒤  ←→ 고개  A/D 옆  Shift 뛰기  V 1·3인칭", "하늘: ↑↓ 앞뒤  ←→ 고개  PgUp/PgDn 위아래  Shift 빠르게",
        "마우스 오른쪽 누른 채 움직이면 고개(걷기·하늘)", "1~6 정류장으로   R 정문 출발 자리   M 작은 지도   P 화면 저장   Esc 끝"]
def minimap(px, py, b):
    S = int(260 * FS_); sc = 0.5 * FS_; surf = pygame.Surface((S, S), pygame.SRCALPHA); surf.fill((255, 255, 255, 190))
    hbs = here_buildings(Point(px, py)); labs = []
    for P, n, pts, num, w_ in BLD:
        if P.distance(Point(px, py)) > 300: continue
        q = [(S / 2 + (x - px) * sc, S / 2 - (y - py) * sc) for x, y in pts]
        on = any(num == h[0] and (n or "") == h[1] for h in hbs)
        pygame.draw.polygon(surf, (240, 200, 120) if on else (160, 190, 215), q); pygame.draw.polygon(surf, (90, 90, 90), q, 1)
        if num: c_ = P.centroid; labs.append((num, S / 2 + (c_.x - px) * sc, S / 2 - (c_.y - py) * sc))
    for num, lx, ly in labs:
        if 0 <= lx < S and 0 <= ly < S - 18:
            t_ = FONT_S.render(num, True, (20, 20, 120)); surf.blit(t_, (lx - t_.get_width() / 2, ly - t_.get_height() / 2))
    for i, (n, x, y) in enumerate(STOPS):
        q = (S / 2 + (x - px) * sc, S / 2 - (y - py) * sc)
        if 0 <= q[0] < S and 0 <= q[1] < S:
            pygame.draw.circle(surf, (220, 40, 40), q, 5); t_ = FONT_S.render(str(i + 1), True, (160, 0, 0)); surf.blit(t_, (q[0] + 5, q[1] - 8))
    fx, fy = fwd(b); pygame.draw.circle(surf, (20, 20, 20), (S // 2, S // 2), 5); pygame.draw.line(surf, (20, 20, 20), (S / 2, S / 2), (S / 2 + fx * 16, S / 2 - fy * 16), 3)
    surf.blit(FONT_S.render("Map data (c) OpenStreetMap contributors, ODbL", True, (40, 40, 40)), (4, S - FONT_S.get_height() - 2))
    return surf
def box(sf, x, y, col=(0, 0, 0, 140)):
    bg = pygame.Surface((sf.get_width() + 8, sf.get_height() + 4), pygame.SRCALPHA); bg.fill(col); scr.blit(bg, (x, y)); scr.blit(sf, (x + 4, y + 2)); return sf.get_height() + 6
# ---- 자가 시험 각본: (시작 s, 끝 s, 누른 키 집합) + (s, 한 번 누름)
K_ = pygame
ST_HOLD = [(0.5, 8, {K_.K_UP}), (8, 12, {K_.K_UP, K_.K_LEFT}), (12, 16, {K_.K_UP, K_.K_RIGHT}), (16, 20, {K_.K_DOWN}), (20, 23.5, {K_.K_DOWN}),
           (25, 30, {K_.K_w}), (30, 30.5, {K_.K_SPACE}), (32, 37, {K_.K_UP, K_.K_d}), (37, 40, {K_.K_DOWN}),
           (40.5, 45, {K_.K_UP}), (45, 47, {K_.K_RIGHT}), (47, 50, {K_.K_UP, K_.K_LSHIFT}),
           (50.5, 53, {K_.K_UP}), (53, 55, {K_.K_PAGEUP}), (55, 57, {K_.K_LEFT}), (57, 59.5, {K_.K_PAGEDOWN})]
ST_TAP = [(2.0, K_.K_h), (3.0, K_.K_h), (5.0, K_.K_m), (6.0, K_.K_m), (24.0, K_.K_r), (31.0, K_.K_3), (33.0, K_.K_v), (36.0, K_.K_v), (38.0, K_.K_p),
          (40.0, K_.K_TAB), (44.0, K_.K_v), (46.0, K_.K_v), (48.0, K_.K_5), (50.0, K_.K_TAB), (58.0, K_.K_2)]
st_done = set(); ST = dict()   # 자가 시험 확인값
logf = open(a.log, "w") if a.log else None
if logf: logf.write("t_wall,t_s,fps_1s,mode,x,y,kmh,bat_pct,power_W,bat_status,ac,dt,hits\n")
b0 = power(); RES.update(bat_start=b0[0], ac_start=b0[3], power_start_W=b0[1])
gaps = []; mode_s = {"drive": 0.0, "walk": 0.0, "sky": 0.0}; info = dict(hbs=[], nb=None, ns=None); mm = [None]; frame = 0
max_kmh = 0.0; walk_m = 0.0; sky_dz = [None, None]; T0 = time.time(); last = T0; next_log = 0.0; next_dt = 2.0; pw_c = (b0, 0.0); err = None
try:
    while not stop[0]:
        now = time.time(); tt = now - T0
        if a.selftest and tt >= a.selftest_s: break
        taps = []
        for e in pygame.event.get():
            if e.type == pygame.QUIT: stop[0] = True
            elif e.type == pygame.KEYDOWN: taps.append(e.key)
            elif e.type == pygame.MOUSEMOTION and mode != "drive" and e.buttons[2]:
                yaw = (yaw + e.rel[0] * 0.15) % 360; pitch = max(-80, min(80, pitch - e.rel[1] * 0.15))
        held = set()
        kp = pygame.key.get_pressed()
        for k in (K_.K_UP, K_.K_DOWN, K_.K_LEFT, K_.K_RIGHT, K_.K_w, K_.K_s, K_.K_a, K_.K_d, K_.K_q, K_.K_e, K_.K_SPACE, K_.K_LSHIFT, K_.K_RSHIFT, K_.K_PAGEUP, K_.K_PAGEDOWN):
            if kp[k]: held.add(k)
        if a.selftest:
            for t0_, t1_, ks in ST_HOLD:
                if t0_ <= tt < t1_: held |= ks
            for i, (t_, k) in enumerate(ST_TAP):
                if tt >= t_ and i not in st_done: st_done.add(i); taps.append(k)
        for k in taps:
            if k == K_.K_ESCAPE: stop[0] = True
            elif k == K_.K_TAB: set_mode({"drive": "walk", "walk": "sky", "sky": "drive"}[mode])
            elif k == K_.K_f: set_mode("sky" if mode != "sky" else ("walk" if walker[0] is not None else "drive"))
            elif k == K_.K_v:
                if mode == "drive": view = "driver" if view == "chase" else "chase"
                elif mode == "walk": wview = "3" if wview == "1" else "1"
            elif k == K_.K_m: show_map = not show_map
            elif k == K_.K_h: show_help = not show_help; help_until = 0
            elif k == K_.K_p: fn = save("p"); note[0] = ("저장 " + Path(fn).name, time.time()); ST["shot"] = fn
            elif k == K_.K_r: goto(SPAWN[0], -SPAWN[1], (SPAWN[5] + 90.0) % 360, "정문 출발 자리"); ST.setdefault("reset_t", tt)
            elif K_.K_1 <= k <= K_.K_6:
                i = k - K_.K_1; n, x, y, yd = STOP6[i]; goto(x, y, (90.0 - yd) % 360, f"{i + 1} {n}")   # 노선 yaw_deg(동쪽 0 반시계) -> 방위
                ST.setdefault("jumps", []).append(dict(t=round(tt, 1), mode=mode, stop=i + 1))
        dtw = min(0.2, max(0.001, now - last)) if frame else DT
        up = K_.K_UP in held or K_.K_w in held; dn = K_.K_DOWN in held or K_.K_s in held
        lf = K_.K_LEFT in held or K_.K_a in held; rt = K_.K_RIGHT in held or K_.K_d in held
        shift = K_.K_LSHIFT in held or K_.K_RSHIFT in held
        kmh = veh_kmh()
        # 운전
        if mode == "drive":
            fs = fwd_speed(); thr = brk = 0.0
            if up:
                if rev and fs < -0.3: brk = 1.0
                else: rev = False; thr = 0.0 if kmh >= a.vmax else 0.75; brk = 0.25 if kmh > a.vmax + 3 else 0.0
            elif dn:
                if not rev and fs > 0.3: brk = 0.8
                else: rev = True; thr = 0.0 if kmh >= 10 else 0.5
            smax = max(0.35, 0.7 - 0.012 * max(0.0, kmh - 10)); tgt = (rt - lf) * smax
            rate = 1.5 if tgt != 0 else 2.5
            steer += max(-rate * dtw, min(rate * dtw, tgt - steer))
            veh.apply_control(carla.VehicleControl(throttle=thr, steer=steer, brake=brk, hand_brake=K_.K_SPACE in held, reverse=rev))
        else:
            veh.apply_control(carla.VehicleControl(throttle=0.0, brake=1.0, hand_brake=True))
        # 걷기·하늘 고개(←→ 90 도/s)
        if mode != "drive":
            yaw = (yaw + (K_.K_RIGHT in held) * 90 * dtw - (K_.K_LEFT in held) * 90 * dtw) % 360
            mvy = (up) - (dn); mvx = (K_.K_d in held) - (K_.K_a in held)
            fx, fy = fwd(yaw); rx, ry = fwd(yaw + 90)
            if mode == "sky":
                mvz = (K_.K_e in held or K_.K_PAGEUP in held) - (K_.K_q in held or K_.K_PAGEDOWN in held); sp = (30.0 if shift else 10.0) * dtw
                fly[0] += (fx * mvy + rx * mvx) * sp; fly[1] += (fy * mvy + ry * mvx) * sp; fly[2] += mvz * sp
            elif walker[0] is not None:
                vx, vy = fx * mvy + rx * mvx, fy * mvy + ry * mvx; n_ = math.hypot(vx, vy)
                walker[0].apply_control(carla.WalkerControl(direction=carla.Vector3D(vx / n_, -vy / n_, 0) if n_ else carla.Vector3D(0, 0, 0), speed=(3.5 if shift else 1.4) if n_ else 0.0))
        # 카메라(차는 다음 틱 자리를 속도로 어림해 따라감)
        if mode == "drive":
            vt = veh.get_transform(); v = veh.get_velocity(); av = veh.get_angular_velocity()
            L = vt.location + carla.Location(v.x * DT, v.y * DT, 0); cy = vt.rotation.yaw + av.z * DT
            fv = carla.Vector3D(math.cos(math.radians(cy)), math.sin(math.radians(cy)), 0); rv = carla.Vector3D(-fv.y, fv.x, 0)
            if view == "chase": cl_ = carla.Location(L.x - fv.x * 9.0, L.y - fv.y * 9.0, L.z + 4.0); rot = carla.Rotation(yaw=cy, pitch=-14.0)
            else: cl_ = carla.Location(L.x + fv.x * 1.3 - rv.x * 0.45, L.y + fv.y * 1.3 - rv.y * 0.45, L.z + 2.0); rot = carla.Rotation(yaw=cy, pitch=-5.0)
            px, py, pb = L.x, -L.y, (cy + 90.0) % 360
        elif mode == "walk" and walker[0] is not None:
            wl = walker[0].get_location(); fx, fy = fwd(yaw)
            if wview == "1": cl_ = carla.Location(wl.x + fx * 0.35, wl.y - fy * 0.35, wl.z - 0.9 + 1.6)
            else: cl_ = carla.Location(wl.x - fx * 4.0, wl.y + fy * 4.0, wl.z + 1.5)
            rot = carla.Rotation(yaw=bearing_to_carla_yaw(yaw), pitch=pitch if wview == "1" else pitch - 10); px, py, pb = wl.x, -wl.y, yaw
        else:
            cl_ = carla.Location(fly[0], -fly[1], fly[2]); rot = carla.Rotation(yaw=bearing_to_carla_yaw(yaw), pitch=pitch); px, py, pb = fly[0], fly[1], yaw
        cam.set_transform(carla.Transform(cl_, rot))
        try: W.tick()
        except RuntimeError as e: err = f"틱 실패: {e}"; print(err, flush=True); break
        frame += 1; now2 = time.time(); gap = now2 - last if frame > 1 else 0.0; last = now2
        if frame > 1: gaps.append(gap); mode_s[mode] += gap
        try: im = Q.get(timeout=5.0)
        except queue.Empty: im = None
        if im is not None:
            arr = np.frombuffer(im.raw_data, dtype=np.uint8).reshape(im.height, im.width, 4)[:, :, :3][:, :, ::-1]
            sf0 = pygame.surfarray.make_surface(arr.swapaxes(0, 1)); scr.blit(sf0 if SC == 1.0 else pygame.transform.scale(sf0, (WW, WH)), (0, 0))
        # 덧그림(무거운 건물 찾기는 5 장마다, 작은 지도는 3 장마다)
        P0 = Point(px, py)
        if frame % 5 == 1:
            info["hbs"] = here_buildings(P0)
            nb = min(((P.distance(P0), n) for P, n, *_ in BLD if n), default=None, key=lambda z: z[0]); info["nb"] = nb
            info["ns"] = min(((math.dist((x, y), (px, py)), n, i) for i, (n, x, y) in enumerate(STOPS)), key=lambda z: z[0])
        win = gaps[-30:]; fps = len(win) / max(1e-6, sum(win)) if win else 0.0
        if now2 >= pw_c[1]: pw_c = (power(), now2 + 5.0)
        bp_, bw_, bs_, bac = pw_c[0]
        mname = {"drive": "운전" + (" (운전석)" if view == "driver" else ""), "walk": "걷기 " + ("1인칭" if wview == "1" else "3인칭"), "sky": "하늘"}[mode]
        lines = [f"{mname}   FPS {fps:4.1f}   위치 ({px:.0f}, {py:.0f})  방위 {pb:.0f}   배터리 {bp_ if bp_ is not None else '?'}%{'' if bac == '1' else ' (배터리 사용)'}"]
        nb = info["nb"]; ns = info["ns"]
        if nb and nb[0] < 30: lines.append(f"가까운 건물: {nb[1]} ({nb[0]:.0f} m)")
        if ns and ns[0] < 80: lines.append(f"가까운 정류장: {ns[2] + 1} {ns[1]} ({ns[0]:.0f} m)")
        y0 = 8
        for t_ in lines: y0 += box(FONT.render(t_, True, (255, 255, 255)), 8, y0)
        if mode == "drive":
            sv = FONT_V.render(f"{kmh:4.1f} km/h{'  후진' if rev else ''}", True, (255, 255, 255)); box(sv, 8, WH - sv.get_height() - 16, (0, 0, 0, 160))
            if K_.K_SPACE in held: y0 += box(FONT.render("손브레이크", True, (255, 220, 120)), 8, y0)
        if time.time() - last_hit[0] < 1.5: y0 += box(FONT.render(f"부딪힘 (R = 출발 자리로)  누적 {hits_[0]}", True, (255, 120, 120)), 8, y0)
        if time.time() - note[0][1] < 2.5: y0 += box(FONT.render(note[0][0], True, (180, 255, 180)), 8, y0)
        hbs = info["hbs"]
        if hbs:
            ttl = "   |   ".join((f"{h[0]}  " if h[0] else "") + (h[1] or "(이름 없음)") + ("" if h[3] else f"  ({h[2]:.0f} m)") for h in hbs)
            sf = FONT_B.render(ttl, True, (255, 255, 255)); bg = pygame.Surface((sf.get_width() + 20, sf.get_height() + 8), pygame.SRCALPHA); bg.fill((20, 40, 90, 190))
            bx = (WW - bg.get_width()) // 2; by = WH - bg.get_height() - 12; scr.blit(bg, (bx, by)); scr.blit(sf, (bx + 10, by + 4))
        if show_map:
            if mm[0] is None or frame % 3 == 1: mm[0] = minimap(px, py, pb)
            scr.blit(mm[0], (WW - mm[0].get_width() - 8, 8))
        if show_help and (time.time() < help_until or help_until == 0):
            hs = [FONT.render(h, True, (255, 255, 255)) for h in HELP]; hw = max(s.get_width() for s in hs) + 24; hh = sum(s.get_height() + 4 for s in hs) + 16
            bg = pygame.Surface((hw, hh), pygame.SRCALPHA); bg.fill((0, 0, 0, 170)); hx = (WW - hw) // 2; hy = int(WH * 0.22); scr.blit(bg, (hx, hy)); yy = hy + 8
            for s in hs: scr.blit(s, (hx + 12, yy)); yy += s.get_height() + 4
        elif show_help and help_until and time.time() >= help_until: show_help = False
        pygame.display.flip()
        # 기록·자가 시험 확인값
        max_kmh = max(max_kmh, kmh) if mode == "drive" else max_kmh
        if mode == "walk" and walker[0] is not None:
            wl2 = walker[0].get_location(); lp = ST.get("_wl")
            if lp: walk_m += math.hypot(wl2.x - lp[0], wl2.y - lp[1]) if math.hypot(wl2.x - lp[0], wl2.y - lp[1]) < 5 else 0.0
            ST["_wl"] = (wl2.x, wl2.y)
        if mode == "sky": sky_dz[0] = fly[2] if sky_dz[0] is None else min(sky_dz[0], fly[2]); sky_dz[1] = fly[2] if sky_dz[1] is None else max(sky_dz[1], fly[2])
        if a.selftest and "jumps" in ST and ST["jumps"] and "jump_err_m" not in ST and mode == "drive" and tt > ST["jumps"][0]["t"] + 0.3:
            n, x, y, _ = STOP6[ST["jumps"][0]["stop"] - 1]; vl = veh.get_location(); ST["jump_err_m"] = round(math.hypot(vl.x - x, -vl.y - y), 2)
        if a.selftest and "reset_t" in ST and "reset_err_m" not in ST and tt > ST["reset_t"] + 0.3:
            vl = veh.get_location(); ST["reset_err_m"] = round(math.hypot(vl.x - SPAWN[0], vl.y - SPAWN[1]), 2)
        if tt >= next_dt and len(gaps) > 10:   # 틱 간격을 벽시계에 맞춤
            g2 = [g for g in gaps[-60:]]; nd = round(min(0.10, max(0.03, sum(g2) / len(g2))) / 0.005) * 0.005
            if abs(nd - DT) >= 0.005:
                DT = nd; s2 = W.get_settings(); s2.fixed_delta_seconds = DT; W.apply_settings(s2)
            next_dt = tt + 2.0
        if logf and tt >= next_log:
            logf.write(f"{time.strftime('%H:%M:%S')},{tt:.1f},{fps:.1f},{mode},{px:.1f},{py:.1f},{kmh:.1f},{bp_ if bp_ is not None else ''},{bw_ if bw_ is not None else ''},{bs_},{bac},{DT:.3f},{hits_[0]}\n"); logf.flush()
            next_log = tt + 0.5
except Exception as e:
    import traceback; traceback.print_exc(); err = f"{type(e).__name__}: {e}"
finally:
    wall = time.time() - T0
    ts = np.cumsum(gaps) if gaps else np.array([0.0]); per_s = [int(((ts >= k) & (ts < k + 1)).sum()) for k in range(int(ts[-1]))] if len(gaps) else []
    b1 = power()
    RES.update(wall_s=round(wall, 1), frames=frame, fps_mean=round(len(gaps) / max(1e-6, sum(gaps)), 2) if gaps else 0, fps_min_1s=min(per_s) if per_s else 0,
               fps_p10_1s=float(np.percentile(per_s, 10)) if per_s else 0, stalls_over_0_25s=int(sum(1 for g in gaps if g > 0.25)), max_gap_s=round(max(gaps), 3) if gaps else 0,
               bat_start=b0[0], bat_end=b1[0], ac_end=b1[3], power_end_W=b1[1], hits=hits_[0], hits_raw=raw_hits[0], mode_s={k: round(v, 1) for k, v in mode_s.items()}, dt_last=DT, max_kmh=round(max_kmh, 1))
    if a.selftest:
        ST.pop("_wl", None)
        ok = (err is None and not stop[0] and wall >= a.selftest_s - 1 and max_kmh >= 10 and ST.get("jump_err_m", 99) < 3 and ST.get("reset_err_m", 99) < 3
              and walk_m >= 3 and sky_dz[0] is not None and (sky_dz[1] - sky_dz[0]) >= 5)
        RES.update(selftest_pass=bool(ok), walk_m=round(walk_m, 1), sky_dz=round((sky_dz[1] or 0) - (sky_dz[0] or 0), 1), **{k: v for k, v in ST.items()})
    if err: RES.update(error=err)
    if logf: logf.close()
    try: cam.stop(); col.stop()
    except Exception: pass
    for x in reversed(MADE):
        try: x.destroy()
        except Exception: pass
    finish_settings()
    out(RES)
    pygame.quit()
