#!/usr/bin/env python3
# 세션107 c2: integration/docs/tools/s89_chase_cam.py 사본(그 파일은 그대로). 바꾼 것: --scale(창만 키워 그림, 센서 --res 그대로, 사용자 결정 6), 글자 크기도 배율, --shots 기본 없음(장 저장할 때만 폴더)
"""세션89 7a: 추적 카메라(라이브 시연용). 기존 실행 스크립트는 그대로 두고 따로 붙이는 보조 클라이언트
- ego(role_name=ego_vehicle)를 기다렸다가 뒤 --back m·위 --up m 에 RGB 카메라를 붙임(spring arm 없이 고정, 차를 따라 돎)
- 월드 설정은 안 바꿈(브리지가 틱을 돌림). 카메라 후처리 --pp(4a, integration/config/s89_camera_pp.json)
- pygame 창 덧그림: 속도(km/h), 가장 가까운 정류장(노선 6곳)과 거리, 30m 안 건물 이름(OSM), 시뮬 시간·창 FPS
- --headless: 창 없이(SDL dummy) --shot-every N 장마다 png 저장. --tmax 초 지나거나 SIGINT/SIGTERM 이면 카메라를 지우고 끝
사용: .venv-carla/bin/python integration/docs/tools/s89_chase_cam.py [--pp f] [--headless --shots dir --shot-every 100] [--tmax 1200]"""
import argparse, json, math, os, queue, signal, sys, time
from pathlib import Path
import numpy as np
import carla
C = Path.home() / "campus_mobility_sim"
ap = argparse.ArgumentParser(); ap.add_argument("--pp", default=str(C / "integration/config/s89_camera_pp.json")); ap.add_argument("--res", default="960x540")
ap.add_argument("--back", type=float, default=9.0); ap.add_argument("--up", type=float, default=4.0); ap.add_argument("--pitch", type=float, default=-14.0)
ap.add_argument("--headless", action="store_true"); ap.add_argument("--shots", default=""); ap.add_argument("--shot-every", type=int, default=0)
ap.add_argument("--tmax", type=float, default=1800); ap.add_argument("--log", default=""); ap.add_argument("--scale", type=float, default=1.0)
a = ap.parse_args()
if a.headless: os.environ["SDL_VIDEODRIVER"] = "dummy"
import pygame
sys.path.insert(0, str(C / "map/scripts")); import s72_common as K
from shapely.geometry import Point, Polygon
BLD = [(Polygon(p).buffer(0), tg.get("name")) for _, p, tg in K.osm_ways(lambda tg: "building" in tg and tg.get("name")) if len(p) >= 4]
NM = {"main_gate_inner_nw": "정문 안쪽", "yangseong_se": "양성재", "back_gate_inner_se": "후문 안쪽", "lib_south_nw": "도서관 남문", "lib_north": "도서관 북문", "middle_gate_s": "개성재"}
ST = [(NM.get(k, k), v["x"], v["y"]) for k, v in json.loads((C / "integration/logs/s90a/check/stops_v33k.json").read_text()).items()]
stop = [False]; signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True)); signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
cl = carla.Client("localhost", 2000); cl.set_timeout(30); W = cl.get_world(); BL = W.get_blueprint_library()
ego = None; t0 = time.time()
while ego is None and not stop[0] and time.time() - t0 < a.tmax:
    for v in W.get_actors().filter("vehicle.*"):
        if v.attributes.get("role_name") == "ego_vehicle": ego = v
    if ego is None: print("ego 기다리는 중", flush=True); time.sleep(2)
if ego is None: sys.exit(1)
RW, RH = map(int, a.res.split("x"))
bp = BL.find("sensor.camera.rgb"); bp.set_attribute("image_size_x", str(RW)); bp.set_attribute("image_size_y", str(RH)); bp.set_attribute("fov", "90")
for k, v in json.loads(Path(a.pp).read_text()).items() if a.pp else []:
    if not k.startswith("_") and bp.has_attribute(k): bp.set_attribute(k, str(v))
cam = W.spawn_actor(bp, carla.Transform(carla.Location(x=-a.back, z=a.up), carla.Rotation(pitch=a.pitch)), attach_to=ego)
Q = queue.Queue(maxsize=2)
def on(im):
    if Q.full():
        try: Q.get_nowait()
        except queue.Empty: pass
    Q.put(im)
cam.listen(on)
SC = max(0.5, a.scale); WW, WH = int(RW * SC), int(RH * SC)
pygame.init(); scr = pygame.display.set_mode((WW, WH)); pygame.display.set_caption("CBNU 셔틀 추적 (s89)")
F = pygame.font.Font("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc", int(20 * SC)) if Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc").exists() else pygame.font.SysFont(None, 22)
a.shot_every and Path(a.shots or ".").mkdir(parents=True, exist_ok=True); n = 0; clk = pygame.time.Clock(); fps = []
logf = open(a.log, "w") if a.log else None
t_start = time.time()
try:
    while not stop[0] and time.time() - t_start < a.tmax:
        for e in pygame.event.get():
            if e.type == pygame.QUIT: stop[0] = True
        try: im = Q.get(timeout=5.0)
        except queue.Empty: continue
        arr = np.frombuffer(im.raw_data, dtype=np.uint8).reshape(im.height, im.width, 4)[:, :, :3][:, :, ::-1]
        sf0 = pygame.surfarray.make_surface(arr.swapaxes(0, 1))
        scr.blit(sf0 if SC == 1.0 else pygame.transform.scale(sf0, (WW, WH)), (0, 0))   # c2: 창만 키움(빠른 scale)
        L = ego.get_location(); P = Point(L.x, -L.y); v = ego.get_velocity(); kmh = 3.6 * math.hypot(v.x, v.y)
        ns = min(ST, key=lambda s: math.dist((s[1], s[2]), (P.x, P.y))); nb = min(BLD, key=lambda b: b[0].distance(P)) if BLD else None
        lines = [f"속도 {kmh:5.1f} km/h   시뮬 {im.timestamp:7.1f}s   창 FPS {clk.get_fps():4.1f}", f"가까운 정류장: {ns[0]} ({math.dist((ns[1], ns[2]), (P.x, P.y)):.0f} m)"]
        if nb and nb[0].distance(P) < 30: lines.append(f"옆 건물: {nb[1]}")
        y = 8
        for t_ in lines:
            sf = F.render(t_, True, (255, 255, 255)); bg = pygame.Surface((sf.get_width() + 10, sf.get_height() + 4), pygame.SRCALPHA); bg.fill((0, 0, 0, 150)); scr.blit(bg, (8, y)); scr.blit(sf, (13, y + 2)); y += sf.get_height() + 6
        pygame.display.flip(); clk.tick(0); n += 1; fps.append(clk.get_fps())
        if a.shot_every and n % a.shot_every == 0: pygame.image.save(scr, str(Path(a.shots) / f"chase_{n:06d}.png"))
        if logf and n % 20 == 0: logf.write(f"{time.time():.1f},{im.timestamp:.2f},{clk.get_fps():.1f},{kmh:.1f}\n"); logf.flush()
finally:
    print(json.dumps(dict(frames=n, fps_mean=round(sum(fps[20:]) / max(1, len(fps[20:])), 1))), flush=True)
    cam.stop(); cam.destroy(); pygame.quit()
    if logf: logf.close()
