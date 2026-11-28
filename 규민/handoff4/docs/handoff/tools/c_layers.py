# 인계 사본: 기록 폴더를 integration/logs/$OUTD(기본 handoff)로
# 세션94: s96b 사본(경로 logs/s94 -> logs/s94)
# 세션91b: s91 사본(경로 s91 -> s91b)
# 세션96b: s96 사본(경로 logs/s96 -> logs/s94)
# 세션96: s91c 사본(경로 logs/s91c -> logs/s94)
# 세션91c: s91b 사본(경로 logs/s91b -> logs/s91c)
# 세션93c: s93b c_layers.py 사본(도우미 s91cc 만 바꿈)
# 세션93b: s93 c_layers.py 사본(도우미 s93bcc 만 바꿈)
# 세션90f: s90e c_layers.py 사본(경로 s90e/carla -> s93/carla, 도우미 s93cc)
# 세션90d: s89 c_layers.py 사본(경로 s89 -> s90d, 도우미 s90dcc 만 바꿈)
"""세션89 4단계: 레이어 v4.8 물체 소환(s90c c_layers.py 를 바탕으로 새 종류를 더함). 종류별로 켜고 끔(--layers / --skip), 지우기(--remove <상태 파일>)
- 나무·관목: static.prop.mesh + scale(표). 가로등: mesh_path 가 LIGHT_PICK 이면 s85 parkLightV2, 아니면 그 메시
- 바닥 꾸밈(deco_walk 판석·deco_pit 구덩이): static.prop.mesh + scale, 높이 z(인도 윗면 위)
- 정문 꾸밈(deco_gate): 정육면체 scale, z = 가운데 높이. 탄력봉(deco_bollard): blueprint
- 글자·OSM 바닥(ground_grass·ground_pave)·건물 메시는 s90c 와 같이 안 올림
출력: <상태 파일>(layer 별 actor id), c_layers_<tag>.json(소환 수·실패·200틱 배율 끔/켬·avail)
사용: .venv-carla/bin/python integration/logs/s93/carla/c_layers.py --file map/data/layers_v48/layers_v48.json --tag v48 [--skip deco_walk,...] [--remove state.json]"""
import argparse, json, math, random, sys, time
from pathlib import Path
import carla
sys.path.insert(0, str(Path(__file__).resolve().parent))
from s91cc import C, S, client, sync, tf, avail, noon
ap = argparse.ArgumentParser(); ap.add_argument("--file", default=str(C / "map/data/layers_v48/layers_v48.json")); ap.add_argument("--tag", default="v48")
ap.add_argument("--layers", default=""); ap.add_argument("--skip", default=""); ap.add_argument("--remove", default=""); ap.add_argument("--no-measure", action="store_true")
a = ap.parse_args()
LIGHT = "/Game/Carla/Static/Pole/SM_Lights/SM_parkLightV2.SM_parkLightV2"
rnd = random.Random(85); cl = client(); W = cl.get_world(); sync(W, True); noon(W); BL = W.get_blueprint_library()
def measure(n=200):
    t0 = time.time(); mn = 99999
    for i in range(n):
        W.tick()
        if i % 50 == 0: mn = min(mn, avail())
    return dict(ticks=n, factor=round(0.05 * n / (time.time() - t0), 3), avail_min=mn)
if a.remove:
    st = json.loads(Path(a.remove).read_text()); ids = [i for v in st["ids"].values() for i in v]
    before = measure() if not a.no_measure else None
    cl.apply_batch_sync([carla.command.DestroyActor(i) for i in ids], True); W.tick()
    out = dict(removed=len(ids), before=before, after=measure() if not a.no_measure else None, avail_end=avail())
    print(json.dumps(out, ensure_ascii=False)); sync(W, False); sys.exit(0)
V = json.loads(Path(a.file).read_text())["actors"]
only = set(a.layers.split(",")) if a.layers else None; skip = set(a.skip.split(",")) if a.skip else set()
res = dict(file=a.file, spawned={}, failed={}, booth=[]); ids = {}
res["off"] = measure() if not a.no_measure else None
def mesh(path, x, y, z, yaw, scale=1.0):
    bp = BL.find("static.prop.mesh"); bp.set_attribute("mesh_path", path)
    if abs(float(scale) - 1.0) > 1e-6: bp.set_attribute("scale", str(scale))
    return W.spawn_actor(bp, tf(x, y, z, yaw))
for x in V:
    L = x["layer"]
    if x["kind"] in ("label", "building") or L in ("ground_grass", "ground_pave") or L in skip or (only and L not in only): continue
    try:
        if x["kind"] == "walker":
            bp = rnd.choice(BL.filter("walker.pedestrian.*"))
            if bp.has_attribute("is_invincible"): bp.set_attribute("is_invincible", "false")
            ac = W.try_spawn_actor(bp, tf(x["x"], x["y"], 1.0, 0))
            if ac is None: raise RuntimeError("try_spawn None")
        elif x["kind"] == "light":
            p = LIGHT if x["mesh_path"] == "LIGHT_PICK" else x["mesh_path"]
            ac = mesh(p, x["x"], x["y"], 0.0 if L == "lights" else x.get("z", 0.152), x["yaw_deg"] - x.get("side", -1) * 90 if L == "lights" else x["yaw_deg"], x.get("scale", 1.0))
        elif x["kind"] == "bollard":
            bp = BL.find(x["bp"]); ac = W.spawn_actor(bp, tf(x["x"], x["y"], 0.0, x["yaw_deg"]))
        elif x["bp"] == "static.prop.mesh":
            ac = mesh(x["mesh_path"], x["x"], x["y"], x.get("z", 0.0), x["yaw_deg"], x.get("scale", 1.0))
            if L == "gates":
                t = ac.get_transform(); res["booth"].append(dict(gate=x["gate"], id=ac.id, x=round(t.location.x, 3), y=round(-t.location.y, 3)))
        else:
            bp = BL.find(x["bp"]); ac = W.spawn_actor(bp, tf(x["x"], x["y"], 0.0, x["yaw_deg"]))
        res["spawned"][L] = res["spawned"].get(L, 0) + 1; ids.setdefault(L, []).append(ac.id)
    except Exception as e:
        k_ = f'{L}:{str(e)[:80]}'; res["failed"][k_] = res["failed"].get(k_, 0) + 1
    if sum(res["spawned"].values()) % 50 == 0: W.tick()
W.tick(); res["on"] = measure() if not a.no_measure else None; res["avail_end"] = avail()
sync(W, False)
(S / f"layers_state_{a.tag}.json").write_text(json.dumps(dict(file=a.file, ids=ids), indent=0))
(S / f"c_layers_{a.tag}.json").write_text(json.dumps(res, ensure_ascii=False, indent=1)); print(json.dumps({k: v for k, v in res.items() if k != "booth"}, ensure_ascii=False))
