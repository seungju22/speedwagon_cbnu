# 세션107 c2: docs/demo/tools_c/s91cc.py 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh
# 인계 사본: 기록 폴더를 integration/logs/$OUTD(기본 handoff)로
# 세션94: s96b 사본(경로 logs/s94 -> logs/s94)
# 세션91b: s91 사본(경로 s91 -> s91b)
# 세션96b: s96 사본(경로 logs/s96 -> logs/s94)
# 세션96: s91c 사본(경로 logs/s91c -> logs/s94)
# 세션91c: s91b 사본(경로 logs/s91b -> logs/s91c)
# 세션93c: s93b s93bcc.py 사본(출력 폴더 s91/carla 만 바꿈)
# 세션93b: s93 s93cc.py 사본(그대로)
# 세션90f: s90e s90ecc.py 사본(경로 s90e/carla -> s93/carla, 도우미 s93cc)
# 세션90d: s89 s89cc.py 사본(경로 s89 -> s90d, 도우미 s90dcc 만 바꿈)
# 세션90b: s90ac.py 사본(출력 폴더만 s90b)
# 세션90c: s90b s90bc.py 사본(경로 s90b -> s90c, xodr v3.11 -> v3.12, Lanelet2 v3.3m -> v3.3o 만 바꿈)
# 세션88b 3단계 공통(s87c.py 사본, 출력 폴더만 s88b). 세션87 4단계 공통(s85c.py 사본, 출력 폴더만 s87). 세션85: (s84c.py 사본, 출력 폴더만 s85. 날씨 한낮 맑음 함수 더함): 접속, 동기 모드, 카메라 한 장, 지도 좌표 -> CARLA 좌표
#   지도 좌표(Lanelet2 local = xodr 평면) (x, y, yaw) -> CARLA (x, -y, -yaw)
import json, math, os, queue, time
from pathlib import Path
import carla

C = Path.home() / "campus_mobility_sim"; S = C / "integration/logs" / os.environ.get("OUTD", "handoff"); SHOTS = S / "shots"; SHOTS.mkdir(parents=True, exist_ok=True)


def client():
    cl = carla.Client("localhost", 2000); cl.set_timeout(60); return cl


def sync(world, on=True, dt=0.05):
    s = world.get_settings(); s.synchronous_mode = on; s.fixed_delta_seconds = dt if on else None; world.apply_settings(s)


def loc(x, y, z=0.0): return carla.Location(x=x, y=-y, z=z)


def tf(x, y, z=0.0, yaw=0.0, pitch=0.0, roll=0.0): return carla.Transform(loc(x, y, z), carla.Rotation(pitch=pitch, yaw=-yaw, roll=roll))


def avail():
    for l in open("/proc/meminfo"):
        if l.startswith("MemAvailable"): return int(l.split()[1]) // 1024


PP = {}   # 세션90d: k_cards 등에서 채움(밑줄 키 빼고)


def shot(world, name, x, y, z, yaw, pitch, w=1280, h=720, fov=90, ticks=6):
    """지도 좌표 자리에서 RGB 한 장(동기 모드 가정). 몇 틱 기다려 렌더가 찬 뒤 마지막 장을 씀"""
    bp = world.get_blueprint_library().find("sensor.camera.rgb")
    for k_, v_ in PP.items(): bp.set_attribute(k_, str(v_))   # 세션90d: 카메라 후처리(s89_camera_pp.json) 넣는 자리
    for k, v in (("image_size_x", w), ("image_size_y", h), ("fov", fov)): bp.set_attribute(k, str(v))
    cam = world.spawn_actor(bp, tf(x, y, z, yaw, pitch)); q = queue.Queue(); cam.listen(q.put)
    img = None
    try:
        for _ in range(ticks):
            world.tick()
            try: img = q.get(timeout=10)
            except queue.Empty: pass
        if img is not None: img.save_to_disk(str(SHOTS / f"{name}.png"))
    finally:
        cam.stop(); cam.destroy(); world.tick()
    return str(SHOTS / f"{name}.png") if img is not None else None


def noon(world):
    """화면은 모두 한낮 맑음 프리셋(carla.WeatherParameters.ClearNoon)"""
    world.set_weather(carla.WeatherParameters.ClearNoon)
