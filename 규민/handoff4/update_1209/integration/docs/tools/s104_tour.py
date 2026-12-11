#!/usr/bin/env python3
"""세션104 2b: 시연용 둘러보기 길(정해진 카메라 경로를 자동으로 따라감). Autoware 없이 CARLA 만. 기존 도구(s96c_walk_mode.py)는 그대로
길: 정문(돌기둥) -> 정문 진입로 -> N2 -> 교차로 -> N13 -> 중앙도서관 쪽(약 550 m, 3분 안)
- 카메라 하나만 놓음(보행자 없음). 자리 = 아래 KF 점(지도 좌표, 도로 가운데 어림), 눈높이 EYE(땅 위, ray 로 땅 높이)
- 움직임은 벽시계 기준: 이동 SPEED m/s, 돌기 TURN 도/s, 멈춰 보기 hold 초. 그래서 FPS 가 낮아도 걸린 시간은 같고 화면만 덜 매끄러움
- 동기 모드(0.05 s), 이 도구가 틱. 끝나면 카메라를 지우고 설정을 되돌림
- 화면 덧그림: 위 왼쪽 시간·FPS, 아래 가운데 지금 볼 건물 이름(KF label), 그 밑 가까운 건물(OSM 이름·번호, 보는 점 40 m 안), 'Map data (c) OpenStreetMap contributors, ODbL'
- 키: 창 모드에서 Space = 시작, Esc = 끝. --auto 면 바로 시작(창 없이 시험할 때 --headless 같이)
- 기록: --log CSV(프레임마다 벽시계 t, 틱, 자리, 방위, 프레임 간격), 끝에 JSON 한 줄(걸린 s, 계획 s, FPS 평균·최저(1 s 창), 끊김 = 프레임 간격 0.25 s 넘음 수·최대 간격)
- --shot-every-s N: N 초마다 화면 저장, 멈춰 보기마다 가운데서 한 장 저장
사용: .venv-carla/bin/python integration/docs/tools/s104_tour.py [--auto --headless] [--tag T] [--shots dir] [--log f.csv]
지도 좌표(x, y) = CARLA (x, -y). 데이터 (c) OpenStreetMap contributors, ODbL 1.0"""
import argparse, json, math, os, queue, sys, time
from pathlib import Path
import numpy as np
import carla
C = Path.home() / "campus_mobility_sim"
ap = argparse.ArgumentParser()
ap.add_argument("--tag", default="tour"); ap.add_argument("--res", default="1280x720"); ap.add_argument("--fov", type=float, default=90)
ap.add_argument("--auto", action="store_true"); ap.add_argument("--headless", action="store_true")
ap.add_argument("--shots", default=str(C / "integration/logs/s104/carla/tour_shots")); ap.add_argument("--shot-every-s", type=float, default=0)
ap.add_argument("--log", default=""); ap.add_argument("--speed", type=float, default=5.0); ap.add_argument("--turn", type=float, default=45.0)
ap.add_argument("--eye", type=float, default=1.7); ap.add_argument("--host", default="localhost"); ap.add_argument("--port", type=int, default=2000)
a = ap.parse_args()
if a.headless: os.environ["SDL_VIDEODRIVER"] = "dummy"
import pygame
RW, RH = map(int, a.res.split("x"))
# ---- 길(지도 좌표). bearing: 북 0 시계. hold 초 동안 bearing 쪽을 봄. bearing None = 지나가는 점
KF = [
    dict(x=297, y=943, bearing=314, hold=4.0, label="정문 (돌기둥)"),
    dict(x=275, y=962, bearing=314, hold=3.0, label="정문 (돌기둥)"),
    dict(x=275, y=962, bearing=125, hold=1.5, label="정문 진입로"),
    dict(x=325, y=924, bearing=None, hold=0, label="정문 진입로"),
    dict(x=348, y=907, bearing=349, hold=4.0, label="N2 법학전문대학원"),
    dict(x=378, y=884, bearing=None, hold=0, label="정문 안쪽 교차로"),
    dict(x=443, y=844, bearing=None, hold=0, label="N13 쪽 길"),
    dict(x=504, y=799, bearing=60, hold=4.0, label="N13 경영대학 본관"),   # 첫 시험(527,832 방위 105)은 벽이 화면을 다 덮어 물러남
    dict(x=525, y=781, bearing=None, hold=0, label="중앙도서관 쪽 길"),
    dict(x=563, y=755, bearing=None, hold=0, label="중앙도서관 쪽 길"),
    dict(x=644, y=689, bearing=204, hold=5.0, label="N12 중앙도서관"),
]
def bdir(p, q): return math.degrees(math.atan2(q[0] - p[0], q[1] - p[1])) % 360
def adiff(h0, h1): return (h1 - h0 + 540) % 360 - 180
# 타임라인: (종류, 시작 t, 길이, 자료)
TL = []; t = 0.0; head = KF[0]["bearing"]
def add(kind, dur, **d):
    global t
    if dur <= 1e-6: return
    TL.append(dict(kind=kind, t0=t, dur=dur, **d)); t += dur
for i, k in enumerate(KF):
    if k["bearing"] is not None and k["hold"] > 0:
        add("turn", abs(adiff(head, k["bearing"])) / a.turn, x=k["x"], y=k["y"], h0=head, h1=k["bearing"], label=k["label"]); head = k["bearing"]
        add("hold", k["hold"], x=k["x"], y=k["y"], h0=head, h1=head, label=k["label"])
    if i + 1 < len(KF):
        n = KF[i + 1]; d = math.dist((k["x"], k["y"]), (n["x"], n["y"]))
        if d < 0.1: continue
        hd = bdir((k["x"], k["y"]), (n["x"], n["y"]))
        add("turn", abs(adiff(head, hd)) / a.turn, x=k["x"], y=k["y"], h0=head, h1=hd, label=n["label"]); head = hd
        add("move", d / a.speed, x=k["x"], y=k["y"], x1=n["x"], y1=n["y"], h0=hd, h1=hd, label=n["label"])
PLAN_S = t
def pose(tt):
    for s in TL:
        if tt < s["t0"] + s["dur"]:
            f = (tt - s["t0"]) / s["dur"]
            if s["kind"] == "move": return s["x"] + (s["x1"] - s["x"]) * f, s["y"] + (s["y1"] - s["y"]) * f, s["h0"], s
            return s["x"], s["y"], (s["h0"] + adiff(s["h0"], s["h1"]) * f) % 360, s
    s = TL[-1]; return s.get("x1", s["x"]), s.get("y1", s["y"]), s["h1"], s
# ---- 건물 이름(OSM). 번호는 세션94 건물 목록
sys.path.insert(0, str(C / "map/scripts"))
import s72_common as K
from shapely.geometry import Point, Polygon
BNUM = {r_["way_id"]: r_ for r_ in json.loads((C / "map/data/layers_v415/buildings_list_s94.json").read_text())["rows"]}
BLD = []
for w_, p, tg in K.osm_ways(lambda tg: "building" in tg):
    if len(p) >= 4:
        P = Polygon(p).buffer(0)
        if P.geom_type == "Polygon" and (tg.get("name") or BNUM.get(w_, {}).get("number")): BLD.append((P, tg.get("name") or "", BNUM.get(w_, {}).get("number", "")))
def near_bld(x, y, h, rng=40.0):
    """보는 쪽 25 m 앞 점에서 rng 안 가장 가까운 이름 건물"""
    fx, fy = math.sin(math.radians(h)), math.cos(math.radians(h)); P0 = Point(x + fx * 25, y + fy * 25)
    c = sorted(((P.distance(P0), n, num) for P, n, num in BLD), key=lambda z: z[0])
    return c[0] if c and c[0][0] <= rng else None
# ---- CARLA
cl = carla.Client(a.host, a.port); cl.set_timeout(30); W = cl.get_world(); BL = W.get_blueprint_library()
orig = W.get_settings(); s_ = W.get_settings(); s_.synchronous_mode = True; s_.fixed_delta_seconds = 0.05; W.apply_settings(s_)
def ground_z(x, y):
    hits = W.cast_ray(carla.Location(x, -y, 40.0), carla.Location(x, -y, -5.0))
    return max([h.location.z for h in hits if h.location.z < 3.0], default=0.0)
# 땅 높이 미리(길 위 2 m 마다). 건물 지붕을 안 잡게 3 m 밑만
GZ = {}
for s in TL:
    if s["kind"] == "move":
        n = max(1, int(math.dist((s["x"], s["y"]), (s["x1"], s["y1"])) / 2))
        for j in range(n + 1):
            x, y = s["x"] + (s["x1"] - s["x"]) * j / n, s["y"] + (s["y1"] - s["y"]) * j / n; GZ[(round(x), round(y))] = ground_z(x, y)
    else: GZ[(round(s["x"]), round(s["y"]))] = ground_z(s["x"], s["y"])
def gz(x, y):
    k = (round(x), round(y))
    if k in GZ: return GZ[k]
    return min(GZ.items(), key=lambda kv: (kv[0][0] - x) ** 2 + (kv[0][1] - y) ** 2)[1]
cbp = BL.find("sensor.camera.rgb"); cbp.set_attribute("image_size_x", str(RW)); cbp.set_attribute("image_size_y", str(RH)); cbp.set_attribute("fov", str(a.fov))
x0, y0, h0, _ = pose(0.0)
def tf(x, y, h): return carla.Transform(carla.Location(x, -y, gz(x, y) + a.eye), carla.Rotation(yaw=h - 90.0, pitch=0.0))
cam = W.spawn_actor(cbp, tf(x0, y0, h0)); Q = queue.Queue(maxsize=2)
def on_img(im):
    if Q.full():
        try: Q.get_nowait()
        except queue.Empty: pass
    Q.put(im)
cam.listen(on_img)
pygame.init(); pygame.font.init(); scr = pygame.display.set_mode((RW, RH)); pygame.display.set_caption("CBNU 둘러보기 길 (s104)")
FN = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
F = pygame.font.Font(FN, 18) if Path(FN).exists() else pygame.font.SysFont(None, 20)
FB = pygame.font.Font(FN, 32) if Path(FN).exists() else pygame.font.SysFont(None, 36)
FS = pygame.font.Font(FN, 13) if Path(FN).exists() else pygame.font.SysFont(None, 14)
Path(a.shots).mkdir(parents=True, exist_ok=True)
def box(sf, x, y, col=(0, 0, 0, 150)):
    bg = pygame.Surface((sf.get_width() + 16, sf.get_height() + 6), pygame.SRCALPHA); bg.fill(col); scr.blit(bg, (x, y)); scr.blit(sf, (x + 8, y + 3)); return bg.get_height()
def draw(tt, x, y, h, seg, fps, top_extra=""):
    try: im = Q.get(timeout=5.0)
    except queue.Empty: im = None
    if im is not None:
        arr = np.frombuffer(im.raw_data, dtype=np.uint8).reshape(im.height, im.width, 4)[:, :, :3][:, :, ::-1]
        scr.blit(pygame.surfarray.make_surface(arr.swapaxes(0, 1)), (0, 0))
    box(F.render(f"둘러보기 길  {tt:5.1f} / {PLAN_S:.0f} s   FPS {fps:4.1f}{top_extra}", True, (255, 255, 255)), 8, 8)
    t1 = FB.render(seg["label"], True, (255, 255, 255)); hh = t1.get_height() + 6
    nb = near_bld(x, y, h); t2 = F.render(("가까운 건물: " + (f"{nb[2]}  " if nb[2] else "") + nb[1]) if nb else " ", True, (255, 255, 255))
    by = RH - hh - t2.get_height() - 30; box(t1, (RW - t1.get_width() - 16) // 2, by, (20, 40, 90, 190))
    if nb: box(t2, (RW - t2.get_width() - 16) // 2, by + hh + 4)
    sf = FS.render("Map data (c) OpenStreetMap contributors, ODbL", True, (230, 230, 230)); scr.blit(sf, (RW - sf.get_width() - 8, RH - sf.get_height() - 4))
    pygame.display.flip(); return im is not None
def save(name):
    fn = Path(a.shots) / f"{a.tag}_{name}.png"; pygame.image.save(scr, str(fn)); return str(fn)
logf = open(a.log, "w") if a.log else None
if logf: logf.write("t_wall,tick,x,y,bearing,seg,gap_s\n")
res = dict(tag=a.tag, plan_s=round(PLAN_S, 1), path_m=round(sum(math.dist((s["x"], s["y"]), (s["x1"], s["y1"])) for s in TL if s["kind"] == "move"), 1))
try:
    # 시작 전: 첫 자리 화면 + 안내. 창 모드면 Space 를 기다림
    started = a.auto
    while not started:
        for e in pygame.event.get():
            if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE): raise KeyboardInterrupt
            if e.type == pygame.KEYDOWN and e.key == pygame.K_SPACE: started = True
        W.tick(); draw(0.0, x0, y0, h0, TL[0], 0.0, "   [Space 시작 / Esc 끝]")
    for _ in range(5): W.tick(); draw(0.0, x0, y0, h0, TL[0], 0.0)   # 첫 그림 데우기(시간에 안 셈)
    T0 = time.time(); tick = 0; gaps = []; last = T0; next_shot = a.shot_every_s if a.shot_every_s else 1e9; held = set(); shots = []
    while True:
        for e in pygame.event.get():
            if e.type == pygame.QUIT or (e.type == pygame.KEYDOWN and e.key == pygame.K_ESCAPE): raise KeyboardInterrupt
        tt = time.time() - T0
        if tt >= PLAN_S: break
        x, y, h, seg = pose(tt)
        cam.set_transform(tf(x, y, h)); W.tick(); tick += 1
        now = time.time(); gap = now - last; last = now; gaps.append(gap)
        win = [g for g in gaps[-30:]]; fps = len(win) / max(1e-6, sum(win))
        draw(tt, x, y, h, seg, fps)
        if logf: logf.write(f"{tt:.3f},{tick},{x:.2f},{y:.2f},{h:.1f},{seg['kind']}:{seg['label']},{gap:.4f}\n")
        if tt >= next_shot: shots.append(save(f"t{int(tt):03d}")); next_shot += a.shot_every_s
        if seg["kind"] == "hold" and id(seg) not in held and tt >= seg["t0"] + seg["dur"] / 2: held.add(id(seg)); shots.append(save(f"hold{len(held):02d}_" + seg["label"].split()[0]))
    wall = time.time() - T0
    # FPS 최저: 1 s 창(벽시계)마다 프레임 수
    ts = np.cumsum(gaps); per_s = [int(((ts >= k) & (ts < k + 1)).sum()) for k in range(int(ts[-1]))] if len(ts) else [0]
    res.update(wall_s=round(wall, 1), frames=tick, fps_mean=round(tick / wall, 2), fps_min_1s=min(per_s) if per_s else 0, fps_p10_1s=float(np.percentile(per_s, 10)) if per_s else 0,
               stalls_over_0_25s=int(sum(1 for g in gaps if g > 0.25)), max_gap_s=round(max(gaps), 3), shots=len(shots))
except KeyboardInterrupt:
    res.update(stopped="esc")
finally:
    if logf: logf.close()
    print(json.dumps(res, ensure_ascii=False), flush=True)
    cam.stop(); cam.destroy(); W.apply_settings(orig); pygame.quit()
