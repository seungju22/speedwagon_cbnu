#!/usr/bin/env python3
# 12/16 sungju: campus life - a few cars driving and students walking around the campus (ASCII only)
# usage: ~/campus_mobility_sim/.venv-carla/bin/python ~/sj/campus_life.py [--cars 6] [--walkers 20] [--seed 1]
# Ctrl+C removes everything it spawned.
import argparse, math, random, signal, sys, time
import os
import carla
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import horn  # 12/16 chanil: on_road / sidewalk / honk helpers (tools/horn.py)

ap = argparse.ArgumentParser()
ap.add_argument("--cars", type=int, default=6)
ap.add_argument("--walkers", type=int, default=20)
ap.add_argument("--seed", type=int, default=1)
ap.add_argument("--vmin", type=float, default=15.0, help="car speed min km/h")
ap.add_argument("--vmax", type=float, default=25.0, help="car speed max km/h")
ap.add_argument("--cross", type=float, default=0.05, help="share of walkers that may cross roads (0..1)")
ap.add_argument("--keep_ego", type=float, default=40.0, help="no car spawns closer than this to the shuttle (m)")
ap.add_argument("--radius", type=float, default=150.0, help="keep life within this distance of the shuttle (m)")
ap.add_argument("--offroad", action="store_true", help="12/16 chanil: spawn and walk to sidewalk points only (cross roads only on the way)")
ap.add_argument("--honk", type=float, default=0.0, help="12/16 chanil: walker on the road ahead of the shuttle longer than this (s) is sent to the sidewalk (0 = off)")
ap.add_argument("--honk_range", type=float, default=30.0)
ap.add_argument("--walk", choices=["side", "nav"], default="side",
                help="12/16t side: 길가(가상 인도)를 걷고 가끔 건넘 (기본) / nav: 예전 CARLA 길찾기 (이 지도엔 인도가 없어 차도를 걸음)")
ap.add_argument("--cross_period", type=float, default=180.0, help="12/16t side: 학생마다 평균 이 초에 한 번 길을 건넘")
a = ap.parse_args()
random.seed(a.seed)

stop = [False]
signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))

cl = carla.Client("localhost", 2000)
cl.set_timeout(20.0)
world = cl.get_world()
world.wait_for_tick(10.0)
cmap = world.get_map()
bpl = world.get_blueprint_library()


def ego():
    for v in world.get_actors().filter("vehicle.*"):
        if v.attributes.get("role_name") == "ego_vehicle":
            return v
    return None


E = ego()
if E is None:
    sys.exit("ego_vehicle not found (start Autoware first)")

car_bps = [b for b in bpl.filter("vehicle.*")
           if b.get_attribute("number_of_wheels").as_int() == 4 and "sprinter" not in b.id
           and not any(k in b.id for k in ("firetruck", "ambulance", "carlacola", "cybertruck", "fusorosa", "european_hgv"))]
lane_wps = [w for w in cmap.generate_waypoints(15.0) if w.lane_type == carla.LaneType.Driving and not w.is_junction]
print(f"lane points {len(lane_wps)}, car models {len(car_bps)}", flush=True)
cars, walkers, ctrls = [], [], []


def far_from_ego(loc, d):
    e = E.get_location()
    return math.hypot(loc.x - e.x, loc.y - e.y) >= d


def spawn_car():
    for _ in range(400):
        wp = random.choice(lane_wps)
        loc = wp.transform.location
        if not far_from_ego(loc, a.keep_ego) or far_from_ego(loc, a.radius):
            continue
        if any(math.hypot(loc.x - c["wp"].transform.location.x, loc.y - c["wp"].transform.location.y) < 25 for c in cars):
            continue
        bp = random.choice(car_bps)
        if bp.has_attribute("color"):
            bp.set_attribute("color", random.choice(bp.get_attribute("color").recommended_values))
        bp.set_attribute("role_name", "campus_car")
        tf = carla.Transform(carla.Location(loc.x, loc.y, loc.z + 0.05), wp.transform.rotation)
        actor = world.try_spawn_actor(bp, tf)
        if actor is None:
            continue
        actor.set_simulate_physics(False)
        return {"a": actor, "wp": wp, "v": 0.0, "vt": random.uniform(a.vmin, a.vmax) / 3.6, "stuck": 0.0}
    return None


for _ in range(a.cars):
    c = spawn_car()
    if c:
        cars.append(c)

world.set_pedestrians_cross_factor(max(0.0, min(1.0, a.cross)))
w_bps = list(bpl.filter("walker.pedestrian.*"))
ctrl_bp = bpl.find("controller.ai.walker")
def near_nav(dmin):
    for _ in range(300):
        loc = world.get_random_location_from_navigation()
        if loc is not None and far_from_ego(loc, dmin) and not far_from_ego(loc, a.radius):
            if a.offroad and horn.on_road(cmap, loc):
                continue
            return loc
    return None


SW = None
if a.walk == "side":   # 12/16t
    import campus_walkers
    SW = campus_walkers.SideWalkers(world, cmap, E, a.walkers, a.radius, cross_period=a.cross_period, seed=a.seed,
                                    on_road=horn.on_road, log=print)
    walkers = SW.actors
for _ in range(a.walkers * 3 if SW is None else 0):
    if len(walkers) >= a.walkers:
        break
    loc = near_nav(15.0)
    if loc is None:
        continue
    bp = random.choice(w_bps)
    if bp.has_attribute("is_invincible"):
        bp.set_attribute("is_invincible", "false")
    bp.set_attribute("role_name", "campus_walker")
    w = world.try_spawn_actor(bp, carla.Transform(carla.Location(loc.x, loc.y, loc.z + 1.0)))
    if w is not None:
        walkers.append(w)
world.wait_for_tick(10.0)
for w in (walkers if SW is None else []):   # 12/16t side 모드는 AI 길찾기 컨트롤러를 안 붙임 (붙이면 우리 조종을 덮어써 차도로 감)
    c = world.try_spawn_actor(ctrl_bp, carla.Transform(), attach_to=w)
    if c is not None:
        ctrls.append(c)
world.wait_for_tick(10.0)
for c in ctrls:
    c.start()
    dst = near_nav(0.0)
    if dst is not None:
        c.go_to_location(dst)
    c.set_max_speed(random.uniform(1.0, 1.6))
print(f"campus life: {len(cars)} cars, {len(walkers)} students ({len(ctrls) if SW is None else len(walkers)} walking"
      f"{', roadside, cross ~every %.0fs' % a.cross_period if SW else ''}). Ctrl+C to remove", flush=True)


def blocked(car):
    tf = car["a"].get_transform()
    f = tf.get_forward_vector()
    p = tf.location
    best = None
    others = [E] + [c["a"] for c in cars if c is not car] + walkers + scen   # 12/16 chanil: + auto_demo scene actors
    for o in others:
        try:
            q = o.get_location()
        except RuntimeError:
            continue
        dx, dy = q.x - p.x, q.y - p.y
        ahead = dx * f.x + dy * f.y
        side = abs(-dx * f.y + dy * f.x)
        lim = 1.5 if o.id == E.id else 2.2   # 12/16t 셔틀은 내 차로 가운데에 있을 때만 막힘 (좁은 길에서 옆 차로 셔틀에 서서 서로 기다리는 일 방지)
        if 0.0 < ahead < 16.0 and side < lim:
            best = ahead if best is None else min(best, ahead)
    return best


t_last, n_tick, fps = time.time(), 0, 0.0
road_t = {}
honked = {}   # 12/16t
scen = []
try:
    while not stop[0]:
        snap = world.wait_for_tick(10.0)
        dt = min(max(snap.timestamp.delta_seconds, 0.0), 0.2)
        for car in list(cars):
            d = blocked(car)
            if d is not None and d < 7.0:
                want = 0.0
            elif d is not None:
                want = min(car["vt"], 0.6 * (d - 6.0))
            else:
                want = car["vt"]
            if car["wp"].is_junction or len(car["wp"].next(8.0)) > 1:
                want = min(want, 3.0)
            acc = 1.5 if want > car["v"] else -3.0
            car["v"] = max(0.0, min(want, car["v"] + acc * dt)) if acc > 0 else max(want, car["v"] + acc * dt)
            step = car["v"] * dt
            if step > 0.01:
                nxt = car["wp"].next(step)
                if not nxt:
                    car["a"].destroy()
                    cars.remove(car)
                    nc = spawn_car()
                    if nc:
                        cars.append(nc)
                    continue
                car["wp"] = random.choice(nxt)
                wl = car["wp"].transform
                car["a"].set_transform(carla.Transform(carla.Location(wl.location.x, wl.location.y, wl.location.z + 0.05), wl.rotation))
            car["stuck"] = car["stuck"] + dt if car["v"] < 0.1 else 0.0
            if car["stuck"] > 60.0 and far_from_ego(car["a"].get_location(), 30.0):
                car["a"].destroy()
                cars.remove(car)
                nc = spawn_car()
                if nc:
                    cars.append(nc)
        if SW is not None:     # 12/16t
            SW.step(dt)
        n_tick += 1
        if n_tick % 20 == 1:   # 12/16 chanil: auto_demo / carla_scene actors (role_name scenario_*/obstacle) so campus cars stop for them
            acts = world.get_actors()   # static props skipped: ~19k of them in the tour world
            scen = [x for x in list(acts.filter("vehicle.*")) + list(acts.filter("walker.*"))
                    if x.attributes.get("role_name", "").startswith("scenario")]
        if a.honk > 0 and n_tick % 10 == 0:   # 12/16 chanil: shuttle-front road walkers -> sidewalk (crossers pass in a few s)
            for w, c in zip(walkers, ctrls):
                try:
                    q = w.get_location()
                    if horn.ahead_of(E, q, a.honk_range, 6.0) and horn.on_road(cmap, q):
                        road_t[w.id] = road_t.get(w.id, 0.0) + 10 * dt
                        if road_t[w.id] > a.honk:
                            dst = horn.sidewalk_near(world, cmap, q, 8.0, 40.0)
                            if dst is not None:
                                honked[w.id] = honked.get(w.id, 0) + 1
                                if honked[w.id] >= 2:   # 12/16t: 두 번째도 차도 위면(내비 요청 실패 등) 인도로 옮김 -> 셔틀과 서로 양보하며 영영 안 막힘
                                    for _ in range(15):     # 셔틀 앞(60 m, 옆 15 m) 이 아닌 인도 -> 다시 셔틀 길로 걸어 들어오지 않게
                                        d2 = horn.sidewalk_near(world, cmap, q, 15.0, 60.0)
                                        if d2 is not None and not horn.ahead_of(E, d2, 60.0, 15.0):
                                            dst = d2
                                            break
                                    c.stop(); w.set_location(dst + carla.Location(z=1.0)); c.start(); c.go_to_location(dst)
                                    print(f"honk: walker {w.id} moved to the sidewalk (nav failed)", flush=True)
                                    honked[w.id] = 0
                                else:
                                    c.go_to_location(dst); c.set_max_speed(1.8)
                                    print(f"honk: walker {w.id} sent to the sidewalk", flush=True)
                            road_t[w.id] = 0.0
                    else:
                        road_t[w.id] = 0.0
                except RuntimeError:
                    pass
        if n_tick % 100 == 0:
            for car in list(cars):
                if far_from_ego(car["a"].get_location(), 1.8 * a.radius):
                    car["a"].destroy()
                    cars.remove(car)
                    nc = spawn_car()
                    if nc:
                        cars.append(nc)
            for w, c in zip(walkers, ctrls):
                try:
                    if far_from_ego(w.get_location(), 1.8 * a.radius):
                        loc = near_nav(25.0)
                        if loc is not None:
                            w.set_location(carla.Location(loc.x, loc.y, loc.z + 1.0))
                            dst = near_nav(0.0)
                            if dst is not None:
                                c.go_to_location(dst)
                    elif random.random() < 0.3:
                        dst = near_nav(0.0)
                        if dst is not None:
                            c.go_to_location(dst)
                except RuntimeError:
                    pass
        if time.time() - t_last >= 10.0:
            fps = n_tick / (time.time() - t_last)
            print(f"sim {fps:4.1f} ticks/s, cars {len(cars)}, students {len(walkers)}"
                  + (f", crossings {SW.n_cross}" if SW else ""), flush=True)
            if SW is not None:
                for ln in SW.debug():
                    print("  on-road:", ln, flush=True)
            t_last, n_tick = time.time(), 0
finally:
    print("removing campus life ...", flush=True)
    for c in ctrls:
        try:
            c.stop()
        except RuntimeError:
            pass
    ids = [c.id for c in ctrls] + [w.id for w in walkers] + [c["a"].id for c in cars]
    cl.apply_batch([carla.command.DestroyActor(i) for i in ids])
    print(f"removed {len(ids)} actors", flush=True)
