#!/usr/bin/env python3
"""세션96c 1d: s94_walk_mode.py 사본. 띠 = 번호 있는 건물을 앞에, 외곽선 30m 안 가까운 둘까지(세션94 판단 4 사용자 결정). 서 있는 자리가 건물 안이면 그 건물이 맨 앞
세션94 1c: s89_walk_mode.py 사본 + 화면 위 '지금 있는 건물 이름·번호' 띠, 번호 적힌 작은 지도(건물 목록 map/data/layers_v415/buildings_list_s94.json).
  띠: 서 있는 자리가 건물 안이면 그 건물, 아니면 외곽선까지 가장 가까운 건물(60m 안). 번호 없는 건물은 이름만. 기록(--log)에 building 칸 더함
세션89 7b: 둘러보기 모드(사람 시점). Autoware 없이 CARLA 만. 기존 실행 스크립트는 그대로 두고 새 도구
- 보행자 하나(walker.pedestrian)를 --start 자리(기본: 정문 부스 옆 남서 인도, 사진 12 자리)에 놓고 걷게 함
- 키: W/S 앞뒤, A/D 옆, Shift 뛰기, 마우스 고개(가로·세로), 1 = 1인칭(눈높이 1.6m), 3 = 3인칭(뒤 4m 위 1.5m), F = 하늘 자유 비행(WASD + Q/E 위아래, Shift 빠르게),
  M = 작은 지도 켬/끔, P = 화면 저장(--shots 폴더), Esc = 끝
- 화면 덧그림: 작은 지도(OSM 건물·지금 자리·보는 방향, 'Map data (c) OpenStreetMap contributors, ODbL'), 가까운 건물 이름(30m), 가까운 정류장(80m), 모드·FPS·위치
- 카메라 후처리: --pp <json>(RGB 카메라 속성 이름: 값). 세션89 4a 값 integration/config/s89_camera_pp.json
- 동기 모드(이 도구가 틱, 0.05s). 다른 클라이언트가 틱을 돌리면 --no-sync
- 자동 시험(창 없이): --auto <경로.json>(지도 좌표 점 열을 따라 걸음) -> 매 틱 자리·발밑 높이·멈춤을 --log 에 씀, --shot-every N 틱마다 화면 저장
- 끝낼 때 만든 actor(보행자·카메라)를 지우고 동기 설정을 되돌림
사용: .venv-carla/bin/python integration/docs/tools/s89_walk_mode.py [--start x,y,yaw] [--pp file] [--auto path.json --log out.csv --shots dir]
지도 좌표(x, y) = CARLA (x, -y)"""
import argparse, json, math, os, queue, sys, time
from pathlib import Path
import numpy as np
import carla
C = Path.home() / "campus_mobility_sim"
ap = argparse.ArgumentParser()
ap.add_argument("--start", default="294,938,122"); ap.add_argument("--tag", default=""); ap.add_argument("--pp", default=""); ap.add_argument("--res", default="1280x720"); ap.add_argument("--fov", type=float, default=90)
ap.add_argument("--no-sync", action="store_true"); ap.add_argument("--auto", default=""); ap.add_argument("--log", default=""); ap.add_argument("--shots", default=str(C / "integration/logs/s89/walk_shots"))
ap.add_argument("--shot-every", type=int, default=0); ap.add_argument("--max-ticks", type=int, default=0); ap.add_argument("--mode", default="1"); ap.add_argument("--headless", action="store_true")
ap.add_argument("--pitch0", type=float, default=0.0); ap.add_argument("--host", default="localhost"); ap.add_argument("--port", type=int, default=2000)
a = ap.parse_args()
if a.headless: os.environ["SDL_VIDEODRIVER"] = "dummy"
import pygame
RW, RH = map(int, a.res.split("x"))
# ---- 덧그림 자료: OSM 건물(이름), 정류장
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
    """[(번호, 이름, 거리, 안인가)] 최대 k. 안에 선 건물이 맨 앞, 그다음 번호 있는 건물(가까운 순), 그다음 번호 없는 이름 건물. 이름·번호 있는 건물만, rng m 안"""
    c = []
    for P, n, _, num, w_ in BLD:
        if not (n or num): continue
        d = P.distance(P0)
        if d <= rng: c.append((num, n or "", d, d == 0.0))
    c.sort(key=lambda z: (not z[3], not z[0], z[2])); return c[:k]
def here_building(P0):
    h = here_buildings(P0); return h[0] if h else None
NM = {"main_gate_inner_nw": "정문 안쪽", "yangseong_se": "양성재", "back_gate_inner_se": "후문 안쪽", "lib_south_nw": "도서관 남문", "lib_north": "도서관 북문", "middle_gate_s": "개성재"}
STOPS = [(NM.get(k, k), v["x"], v["y"]) for k, v in json.loads((C / "integration/logs/s90a/check/stops_v33k.json").read_text()).items()]
# ---- CARLA
cl = carla.Client(a.host, a.port); cl.set_timeout(30); W = cl.get_world(); BL = W.get_blueprint_library(); MP = W.get_map()
orig = W.get_settings()
if not a.no_sync:
    s = W.get_settings(); s.synchronous_mode = True; s.fixed_delta_seconds = 0.05; W.apply_settings(s)
sx, sy, syaw = map(float, a.start.split(","))
def ground_z(x, y):
    hits = W.cast_ray(carla.Location(x, -y, 30.0), carla.Location(x, -y, -5.0))
    return max([h.location.z for h in hits], default=0.0)
bp = BL.find("walker.pedestrian.0001")
if bp.has_attribute("is_invincible"): bp.set_attribute("is_invincible", "false")
walker = W.try_spawn_actor(bp, carla.Transform(carla.Location(sx, -sy, ground_z(sx, sy) + 1.0), carla.Rotation(yaw=-syaw + 90)))
if walker is None: print("보행자 소환 실패", flush=True); W.apply_settings(orig); sys.exit(1)
cbp = BL.find("sensor.camera.rgb"); cbp.set_attribute("image_size_x", str(RW)); cbp.set_attribute("image_size_y", str(RH)); cbp.set_attribute("fov", str(a.fov))
PP = json.loads(Path(a.pp).read_text()) if a.pp else {}
for k, v in PP.items():
    if k.startswith("_"): continue
    if cbp.has_attribute(k): cbp.set_attribute(k, str(v))
cam = W.spawn_actor(cbp, carla.Transform(carla.Location(sx, -sy, 2.0)))
Q = queue.Queue(maxsize=2)
def on_img(im):
    if Q.full():
        try: Q.get_nowait()
        except queue.Empty: pass
    Q.put(im)
cam.listen(on_img)
pygame.init(); pygame.font.init()
scr = pygame.display.set_mode((RW, RH)); pygame.display.set_caption("CBNU 둘러보기 (s94)")
FONT = None
for f in ("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
    if Path(f).exists(): FONT = pygame.font.Font(f, 18); FONT_S = pygame.font.Font(f, 12); break
if FONT is None: FONT = pygame.font.SysFont(None, 20); FONT_S = pygame.font.SysFont(None, 14)
FONT_B = pygame.font.Font(f, 30) if FONT is not None and Path(f).exists() else pygame.font.SysFont(None, 34)
interactive = not a.auto and not a.headless
if interactive: pygame.mouse.set_visible(False); pygame.event.set_grab(True)
mode = a.mode; show_map = True; yaw = syaw; pitch = a.pitch0   # yaw: 지도 방위(북 0 시계방향)
fly = [sx, sy, 30.0]
if mode == "F": fly = [sx, sy, 45.0]; pitch = -40.0   # 자유 비행으로 시작(시험 화면용)
path = json.loads(Path(a.auto).read_text())["pts"] if a.auto else []
pi = 0; Path(a.shots).mkdir(parents=True, exist_ok=True)
logf = open(a.log, "w") if a.log else None
if logf: logf.write("tick,x,y,z_walker,z_ground,speed,cmd,mode,target,building\n")
clock = pygame.time.Clock(); tick = 0; stuck = 0; fps_hist = []
def bearing_to_carla_yaw(b): return b - 90.0   # 지도 방위 b(북 0 시계) -> CARLA yaw(x 축 0, 시계 = +, y 뒤집힘)
def fwd(b): return math.sin(math.radians(b)), math.cos(math.radians(b))   # 지도 (dx, dy)
def save(tag):
    fn = Path(a.shots) / f"{a.tag + '_' if a.tag else ''}{tag}_{tick:06d}.png"; pygame.image.save(scr, str(fn)); return fn
def minimap(px, py, b):
    S = 260; sc = 0.5; surf = pygame.Surface((S, S), pygame.SRCALPHA); surf.fill((255, 255, 255, 190))
    hbs = here_buildings(Point(px, py)); hb = hbs[0] if hbs else None; labs = []
    for P, n, pts, num, w_ in BLD:
        if P.distance(Point(px, py)) > 300: continue
        q = [(S / 2 + (x - px) * sc, S / 2 - (y - py) * sc) for x, y in pts]
        on = any(num == h[0] and (n or "") == h[1] for h in hbs)
        pygame.draw.polygon(surf, (240, 200, 120) if on else (160, 190, 215), q); pygame.draw.polygon(surf, (90, 90, 90), q, 1)
        if num:
            c_ = P.centroid; labs.append((num, S / 2 + (c_.x - px) * sc, S / 2 - (c_.y - py) * sc))
    for num, lx, ly in labs:
        if 0 <= lx < S and 0 <= ly < S - 18:
            t_ = FONT_S.render(num, True, (20, 20, 120)); surf.blit(t_, (lx - t_.get_width() / 2, ly - t_.get_height() / 2))
    for n, x, y in STOPS:
        q = (S / 2 + (x - px) * sc, S / 2 - (y - py) * sc)
        if 0 <= q[0] < S and 0 <= q[1] < S: pygame.draw.circle(surf, (220, 40, 40), q, 4)
    fx, fy = fwd(b); pygame.draw.circle(surf, (20, 20, 20), (S // 2, S // 2), 5); pygame.draw.line(surf, (20, 20, 20), (S / 2, S / 2), (S / 2 + fx * 16, S / 2 - fy * 16), 3)
    surf.blit(FONT_S.render("Map data (c) OpenStreetMap contributors, ODbL", True, (40, 40, 40)), (4, S - 16))
    return surf
running = True; t_start = time.time()
try:
    while running:
        cmd = ""
        dt = 0.05
        for e in pygame.event.get():
            if e.type == pygame.QUIT: running = False
            elif e.type == pygame.KEYDOWN:
                if e.key == pygame.K_ESCAPE: running = False
                elif e.key == pygame.K_1: mode = "1"
                elif e.key == pygame.K_3: mode = "3"
                elif e.key == pygame.K_f:
                    if mode != "F": wl = walker.get_location(); fly = [wl.x, -wl.y, wl.z + 25.0]; pitch = -40.0
                    mode = "F" if mode != "F" else "1"
                elif e.key == pygame.K_m: show_map = not show_map
                elif e.key == pygame.K_p: print("저장", save("p"), flush=True)
            elif e.type == pygame.MOUSEMOTION and interactive:
                yaw = (yaw + e.rel[0] * 0.15) % 360; pitch = max(-80, min(80, pitch - e.rel[1] * 0.15))
        keys = pygame.key.get_pressed() if interactive else None
        mvx = mvy = mvz = 0.0; run_ = False
        if interactive:
            mvy = (keys[pygame.K_w] - keys[pygame.K_s]); mvx = (keys[pygame.K_d] - keys[pygame.K_a]); mvz = (keys[pygame.K_e] - keys[pygame.K_q])
            run_ = keys[pygame.K_LSHIFT] or keys[pygame.K_RSHIFT]
        elif path and pi < len(path):   # 자동 걷기: 다음 점 쪽으로
            wl = walker.get_location(); tx, ty = path[pi]; d = math.dist((wl.x, -wl.y), (tx, ty))
            if d < 1.0: pi += 1
            else: yaw = math.degrees(math.atan2(tx - wl.x, ty + wl.y)) % 360; mvy = 1.0; cmd = f"to{pi}"
        elif path: running = False
        fx, fy = fwd(yaw); rx, ry = fwd(yaw + 90)
        if mode == "F":
            sp = (30.0 if run_ else 10.0) * dt
            fly[0] += (fx * mvy + rx * mvx) * sp; fly[1] += (fy * mvy + ry * mvx) * sp; fly[2] += mvz * sp
            walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(0, 0, 0), speed=0.0))
        else:
            vx, vy = fx * mvy + rx * mvx, fy * mvy + ry * mvx; n = math.hypot(vx, vy)
            if n > 0: walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(vx / n, -vy / n, 0), speed=3.5 if run_ else 1.4))
            else: walker.apply_control(carla.WalkerControl(direction=carla.Vector3D(0, 0, 0), speed=0.0))
        wt = walker.get_transform(); wl = wt.location; px, py = wl.x, -wl.y
        if mode == "1": cl_ = carla.Location(wl.x + fx * 0.35, wl.y - fy * 0.35, wl.z - 0.9 + 1.6)   # 보행자 중심은 땅 위 약 0.9m. 머리 안이 비쳐(세션89 첫 시험) 보는 방향으로 0.35m 앞
        elif mode == "3": cl_ = carla.Location(wl.x - fx * 4.0, wl.y + fy * 4.0, wl.z + 1.5)
        else: cl_ = carla.Location(fly[0], -fly[1], fly[2])
        cam.set_transform(carla.Transform(cl_, carla.Rotation(yaw=bearing_to_carla_yaw(yaw), pitch=pitch if mode != "3" else pitch - 10)))
        if not a.no_sync: W.tick()
        else: W.wait_for_tick()
        tick += 1
        try: im = Q.get(timeout=5.0)
        except queue.Empty: im = None
        if im is not None:
            arr = np.frombuffer(im.raw_data, dtype=np.uint8).reshape(im.height, im.width, 4)[:, :, :3][:, :, ::-1]
            scr.blit(pygame.surfarray.make_surface(arr.swapaxes(0, 1)), (0, 0))
        # 덧그림
        P0 = Point(px, py) if mode != "F" else Point(fly[0], fly[1])
        nb = sorted(((P.distance(P0), n) for P, n, *_ in BLD if n), key=lambda z: z[0])[:1]
        ns = sorted(((math.dist((x, y), (P0.x, P0.y)), n) for n, x, y in STOPS))[:1]
        lines = [f"모드 {'1인칭' if mode == '1' else '3인칭' if mode == '3' else '자유 비행'}  FPS {clock.get_fps():.1f}  위치 ({P0.x:.0f}, {P0.y:.0f})  방위 {yaw:.0f}"]
        if nb and nb[0][0] < 30: lines.append(f"가까운 건물: {nb[0][1]} ({nb[0][0]:.0f} m)")
        if ns and ns[0][0] < 80: lines.append(f"가까운 정류장: {ns[0][1]} ({ns[0][0]:.0f} m)")
        y0 = 8
        for t_ in lines:
            sf = FONT.render(t_, True, (255, 255, 255)); bg = pygame.Surface((sf.get_width() + 8, sf.get_height() + 4), pygame.SRCALPHA); bg.fill((0, 0, 0, 140))
            scr.blit(bg, (8, y0)); scr.blit(sf, (12, y0 + 2)); y0 += sf.get_height() + 6
        hbs = here_buildings(P0); hb = hbs[0] if hbs else None
        if hbs:
            ttl = "   |   ".join((f"{h[0]}  " if h[0] else "") + (h[1] or "(이름 없음)") + ("" if h[3] else f"  ({h[2]:.0f} m)") for h in hbs)
            sf = FONT_B.render(ttl, True, (255, 255, 255)); bg = pygame.Surface((sf.get_width() + 20, sf.get_height() + 8), pygame.SRCALPHA); bg.fill((20, 40, 90, 190))
            bx = (RW - bg.get_width()) // 2; by = RH - bg.get_height() - 12; scr.blit(bg, (bx, by)); scr.blit(sf, (bx + 10, by + 4))
        if show_map: scr.blit(minimap(P0.x, P0.y, yaw), (RW - 268, 8))
        pygame.display.flip(); clock.tick(60 if interactive else 0); fps_hist.append(clock.get_fps())
        sp_ = math.hypot(walker.get_velocity().x, walker.get_velocity().y)
        if logf: logf.write(f"{tick},{px:.2f},{py:.2f},{wl.z:.3f},{ground_z(px, py) if tick % 10 == 0 else ''},{sp_:.2f},{cmd},{mode},{pi},{'/'.join((h[0] or h[1]) for h in hbs)}\n")
        if cmd and tick > 20 and sp_ < 0.2: stuck += 1
        if a.shot_every and tick % a.shot_every == 0: save("auto")
        if a.max_ticks and tick >= a.max_ticks: running = False
finally:
    el = time.time() - t_start
    print(json.dumps(dict(ticks=tick, wall_s=round(el, 1), fps_mean=round(sum(fps_hist[10:]) / max(1, len(fps_hist[10:])), 1), stuck_ticks=stuck, reached=pi, path_n=len(path)), ensure_ascii=False), flush=True)
    if logf: logf.close()
    cam.stop(); cam.destroy(); walker.destroy()
    W.apply_settings(orig); pygame.quit()
