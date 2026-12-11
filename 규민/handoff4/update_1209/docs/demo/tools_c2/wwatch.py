# 세션107 c2: docs/demo/tools_c/wwatch.py 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh
# 세션94: s96b 사본(경로 logs/s94 -> logs/s94)
# 세션105b: s105 사본. 주석 아닌 줄의 s105 -> s105b(경로·OUTD·inhibit 이름), run_scn.sh 는 회차 스크립트 s104 -> s105b_run_loop_scn.sh. 그 밖에 바꾼 것은 그 줄에 적음
# 세션105: s102 사본. 주석 아닌 줄의 s102 -> s105(경로·OUTD·회차 이름·inhibit 이름). 그 밖에 바꾼 것은 그 줄에 적음
# 세션91b: s91 사본(경로 s91 -> s91b)
# 세션96b: s96 사본(경로 logs/s96 -> logs/s94)
# 세션96: s91c 사본(경로 logs/s91c -> logs/s94)
# 세션91c: s91b 사본(경로 logs/s91b -> logs/s91c)
# 세션91: s90f wwatch.py 사본(도우미 s91cc 만 바꿈)
# 세션90f: s90e wwatch.py 사본(경로 s90e/carla -> s90f/carla, 도우미 s90fcc)
# 세션90e: s90d wwatch.py 사본(경로 s90d/carla -> s90f/carla, 도우미 s90ecc)
# 세션90d: s89 wwatch.py 사본(경로 s89 -> s90d, 도우미 s90dcc 만 바꿈)
"""세션90b: s90a wwatch.py 사본(도우미 s90cc). 세션90a 4b·4c: s88b wwatch.py 사본(도우미만 s90ac). 세션88b 3b·3c·3d 주행 중 보조 클라이언트(s87 uwatch.py 사본 + 바퀴 높이). 월드 설정은 안 바꿈(브리지가 틱을 돌림)
# 세션89: s90c wwatch.py 사본(도우미 s90dcc 만 바꿈)
# 세션90c: s90b wwatch.py 사본(경로 s90b -> s90c, xodr v3.11 -> v3.12, Lanelet2 v3.3m -> v3.3o 만 바꿈)
매 틱: 자차(role_name ego_vehicle) 자세(x, y, z, yaw, roll, pitch, 지도 좌표), bbox 바닥 네 모서리, 네 바퀴 가운데 자리(get_physics_control().wheels[i].position, cm -> m)
  바퀴 높이로 '턱을 밟음'을 가림(CARLA get_waypoint 점 찾기 안 씀). physics control 은 PHYS 틱마다(기본 1)
가운데(지도 좌표) CAM_R m 안에 처음 들어오면 그 위 Z m 에 아래 보는 카메라(SKIP 틱마다 한 장, 최대 NMAX)
사용: python wwatch.py <tag> <cx> <cy> [--z 32] [--cam-r 14] [--skip 15] [--nmax 12] [--tmax 900] [--phys 1]   끝: SIGINT(기록을 쓰고 끝)
출력: wwatch_<tag>.json, shots/w_<tag>_<frame>.png"""
import argparse, json, math, signal, time
import carla
from s91cc import C, S, client, tf
ap = argparse.ArgumentParser(); ap.add_argument("tag"); ap.add_argument("cx", type=float); ap.add_argument("cy", type=float)
ap.add_argument("--z", type=float, default=32); ap.add_argument("--cam-r", type=float, default=14); ap.add_argument("--skip", type=int, default=15)
ap.add_argument("--nmax", type=int, default=12); ap.add_argument("--tmax", type=float, default=900); ap.add_argument("--phys", type=int, default=1)
a = ap.parse_args(); cl = client(); W = cl.get_world(); stop = [False]
signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True)); signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
ego = None; t0 = time.time()
while ego is None and not stop[0] and time.time() - t0 < a.tmax:
    for v in W.get_actors().filter("vehicle.*"):
        if v.attributes.get("role_name") == "ego_vehicle": ego = v
    time.sleep(1)
rows, shots = [], []; cam = None; nshot = [0]; inside_done = False; bb = ego.bounding_box if ego else None; ptime = []
info = dict(tag=a.tag, center=[a.cx, a.cy], bbox_extent=[bb.extent.x, bb.extent.y, bb.extent.z] if bb else None, bbox_loc=[bb.location.x, bb.location.y, bb.location.z] if bb else None,
            cols="frame sim x y z yaw roll pitch bbox_bottom4 wheels4[x,y,z](FL FR RL RR, 0.9.15 physics wheels 순서)")
k = 0
while ego is not None and not stop[0] and time.time() - t0 < a.tmax:
    try: snap = W.wait_for_tick(10.0)
    except RuntimeError: continue
    if not ego.is_alive: break
    try:
        t = ego.get_transform(); vs = ego.bounding_box.get_world_vertices(t)
        pc = ego.get_physics_control() if k % a.phys == 0 else None
    except RuntimeError:   # 주행 끝에 브리지가 자차를 지우면 여기서 끝(s88b 첫 B 에서 기록 없이 죽어 고침)
        break
    x, y = t.location.x, -t.location.y
    bot = sorted(vs, key=lambda p: p.z)[:4]
    pts = [(round(p.x, 3), round(-p.y, 3)) for p in bot]
    cxy = (sum(p[0] for p in pts) / 4, sum(p[1] for p in pts) / 4); pts.sort(key=lambda p: math.atan2(p[1] - cxy[1], p[0] - cxy[0]))
    wh = None
    if pc is not None:
        wh = [[round(w.position.x / 100, 3), round(-w.position.y / 100, 3), round(w.position.z / 100, 3)] for w in pc.wheels]
    k += 1
    rows.append([snap.frame, round(snap.timestamp.elapsed_seconds, 3), round(x, 3), round(y, 3), round(t.location.z, 4), round(-t.rotation.yaw, 2),
                 round(t.rotation.roll, 3), round(t.rotation.pitch, 3), pts, wh])
    d = math.dist((x, y), (a.cx, a.cy))
    if cam is None and d < a.cam_r and not inside_done:
        bp = W.get_blueprint_library().find("sensor.camera.rgb")
        for kk, v in (("image_size_x", 960), ("image_size_y", 960), ("fov", 70)): bp.set_attribute(kk, str(v))
        cam = W.spawn_actor(bp, tf(a.cx, a.cy, a.z, 0.0, -90.0)); fr0 = [snap.frame]
        def cb(img):
            if (img.frame - fr0[0]) % a.skip == 0 and nshot[0] < a.nmax:
                p = str(S / "shots" / f"w_{a.tag}_{img.frame}.png"); img.save_to_disk(p); shots.append(p); nshot[0] += 1
        cam.listen(cb)
    if cam is not None and (d > a.cam_r + 6 or nshot[0] >= a.nmax):
        cam.stop(); cam.destroy(); cam = None; inside_done = True
if cam is not None: cam.stop(); cam.destroy()
info.update(ticks=len(rows), shots=shots, phys_ms_mean=round(1000 * sum(ptime) / max(1, len(ptime)), 2), rows=rows)
(S / f"wwatch_{a.tag}.json").write_text(json.dumps(info)); print("ticks", len(rows), "shots", len(shots), "phys_ms", info["phys_ms_mean"])
