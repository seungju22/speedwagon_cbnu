#!/usr/bin/env python3
"""경적: 셔틀 앞 차도에 있는 학생(walker)을 가까운 인도 목적지로 서둘러 걸어가게 함 (CARLA 교내 생활용, 12/16 찬일)

    ~/campus_mobility_sim/.venv-carla/bin/python tools/horn.py [--range 30] [--side 6]
지우거나 순간이동하지 않음 (걷기 AI 붙은 walker 는 set_location 이 안 먹고, 지우면 정답 인지 gt_objects2 에 유령이 남음).
auto_demo 가 세우는 장면 보행자(role_name scenario_*)는 건드리지 않음. campus_life.py 도 같은 함수를 씀.
"""
import argparse, math, random
import carla


def on_road(cmap, q):
    """차도(Driving 차로) 위인지: 가장 가까운 차로 가운데선에서 차로 폭 절반 안"""
    wp = cmap.get_waypoint(q, project_to_road=True, lane_type=carla.LaneType.Driving)
    if wp is None:
        return False
    c = wp.transform.location
    return math.hypot(q.x - c.x, q.y - c.y) < 0.5 * wp.lane_width + 0.3


def sidewalk_near(world, cmap, q, dmin=15.0, dmax=60.0, tries=300):
    """q 에서 dmin~dmax m 떨어진 인도(차도 아닌 걷기 길) 위 점"""
    for _ in range(tries):
        loc = world.get_random_location_from_navigation()
        if loc is None:
            continue
        d = math.hypot(loc.x - q.x, loc.y - q.y)
        if dmin <= d <= dmax and not on_road(cmap, loc):
            return loc
    return None


def ahead_of(ego, q, rng, side):
    tf = ego.get_transform(); f = tf.get_forward_vector(); p = tf.location
    dx, dy = q.x - p.x, q.y - p.y
    return -4.0 < dx * f.x + dy * f.y < rng and abs(-dx * f.y + dy * f.x) < side


def honk(world, cmap, ego, walkers_ctrls, rng=30.0, side=6.0):
    """walkers_ctrls: [(walker, controller)]. 셔틀 앞 차도 위 학생을 인도 목적지로 보냄. 보낸 수"""
    n = 0
    for w, c in walkers_ctrls:
        try:
            if w.attributes.get("role_name", "").startswith("scenario"):
                continue
            q = w.get_location()
            if not (ahead_of(ego, q, rng, side) and on_road(cmap, q)):
                continue
            dst = sidewalk_near(world, cmap, q, 8.0, 40.0)
            if dst is not None:
                c.go_to_location(dst); c.set_max_speed(1.8); n += 1
        except RuntimeError:
            pass
    return n


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--range", type=float, default=30.0); ap.add_argument("--side", type=float, default=6.0)
    a = ap.parse_args()
    cl = carla.Client("localhost", 2000); cl.set_timeout(20.0); world = cl.get_world(); world.wait_for_tick(5.0)
    ego = next(v for v in world.get_actors().filter("vehicle.*") if v.attributes.get("role_name") == "ego_vehicle")
    wc = [(c.parent, c) for c in world.get_actors().filter("controller.ai.walker") if c.parent]
    print("honk: sent", honk(world, world.get_map(), ego, wc, a.range, a.side), "walkers to the sidewalk")
