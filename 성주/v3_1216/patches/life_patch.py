import sys
p = sys.argv[1]; s = open(p).read()
if "near_nav" in s:
    print("already patched"); sys.exit(0)
R = [
('''ap.add_argument("--keep_ego", type=float, default=40.0, help="no car spawns closer than this to the shuttle (m)")''',
'''ap.add_argument("--keep_ego", type=float, default=40.0, help="no car spawns closer than this to the shuttle (m)")
ap.add_argument("--radius", type=float, default=150.0, help="keep life within this distance of the shuttle (m)")'''),
('''        if not far_from_ego(loc, a.keep_ego):
            continue
        if any(''','''        if not far_from_ego(loc, a.keep_ego) or far_from_ego(loc, a.radius):
            continue
        if any('''),
('''    for _ in range(50):
        wp = random.choice(lane_wps)''','''    for _ in range(400):
        wp = random.choice(lane_wps)'''),
('''    loc = world.get_random_location_from_navigation()
    if loc is None or not far_from_ego(loc, 15.0):
        continue''','''    loc = near_nav(15.0)
    if loc is None:
        continue'''),
('''for _ in range(a.walkers * 3):''','''def near_nav(dmin):
    for _ in range(300):
        loc = world.get_random_location_from_navigation()
        if loc is not None and far_from_ego(loc, dmin) and not far_from_ego(loc, a.radius):
            return loc
    return None


for _ in range(a.walkers * 3):'''),
('''    dst = world.get_random_location_from_navigation()
    if dst is not None:
        c.go_to_location(dst)
    c.set_max_speed''','''    dst = near_nav(0.0)
    if dst is not None:
        c.go_to_location(dst)
    c.set_max_speed'''),
('''        n_tick += 1
        if time.time() - t_last >= 10.0:''','''        n_tick += 1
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
        if time.time() - t_last >= 10.0:'''),
]
for old, new in R:
    if s.count(old) != 1:
        print("ANCHOR FAIL", repr(old[:50])); sys.exit(1)
    s = s.replace(old, new, 1)
open(p, "w").write(s); print("patched OK")
