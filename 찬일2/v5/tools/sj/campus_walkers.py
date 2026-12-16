#!/usr/bin/env python3
# 12/16t: campus students that walk on the roadside (virtual sidewalk) and only sometimes cross the road
# 이 지도(OpenDRIVE)에는 인도 차로가 없어 CARLA 보행자 길(navmesh)이 차도 위에도 깔림 -> AI 길찾기를 쓰면 학생이 차도를 따라 걷고
# 차도 위 목적지에 서 있음. 그래서 차로 바깥 가장자리에서 1.2~2.2 m 떨어진 '가상 인도'를 직접 따라 걷게 하고,
# 가끔(학생마다 평균 cross_period 초에 한 번) 셔틀 바로 앞이 아닐 때만 차도를 직각으로 건넌다.
import math
import random

import carla

DRIVING = carla.LaneType.Driving


def rightmost(wp):
    """같은 방향 차로 중 가장 오른쪽 (그 오른쪽 가장자리가 길가)"""
    seen = 0
    while seen < 6:
        r = wp.get_right_lane()
        if r is None or r.lane_type != DRIVING or r.lane_id * wp.lane_id <= 0:
            break
        wp, seen = r, seen + 1
    return wp


def far_side(wp):
    """길 건너편 차로 중 가장 바깥(건너편 길가) 차로. 없으면 None"""
    w, n = wp, 0
    while n < 6:                                         # 같은 방향 차로들을 왼쪽으로
        l = w.get_left_lane()
        if l is None or l.lane_type != DRIVING:
            return None
        if l.lane_id * w.lane_id < 0:                     # 가운데 선 넘음 -> 맞은편 차로
            return rightmost(l)
        w, n = l, n + 1
    return None


def side_pt(wp, off):
    t = wp.transform
    r = t.get_right_vector()
    d = 0.5 * wp.lane_width + off
    return carla.Location(t.location.x + r.x * d, t.location.y + r.y * d, t.location.z)


_EDGE = {}


def edge_pt(cmap, wp, sgn, off, on_road):
    """차로 가운데에서 sgn(+1 오른쪽 / -1 왼쪽)으로 0.5 m 씩 나가 차도가 끝나는 곳 + off.
    (이 지도는 차로마다 따로 된 길이라 '가장 오른쪽 차로' 로는 길가를 못 찾음)"""
    key = (wp.id, sgn)
    if key not in _EDGE:
        t = wp.transform
        r = t.get_right_vector()
        d = 0.5 * wp.lane_width
        for _ in range(50):
            p = carla.Location(t.location.x + r.x * sgn * d, t.location.y + r.y * sgn * d, t.location.z)
            if not on_road(cmap, p):
                break
            d += 0.5
        _EDGE[key] = d
    t = wp.transform
    r = t.get_right_vector()
    d = _EDGE[key] + off
    return carla.Location(t.location.x + r.x * sgn * d, t.location.y + r.y * sgn * d, t.location.z)


def ahead_of(ego, q, rng, side):
    tf = ego.get_transform(); f = tf.get_forward_vector(); p = tf.location
    dx, dy = q.x - p.x, q.y - p.y
    return -6.0 < dx * f.x + dy * f.y < rng and abs(-dx * f.y + dy * f.x) < side


class SideWalkers:
    def __init__(self, world, cmap, ego, n, radius, cross_period=180.0, keep_front=25.0, seed=1, on_road=None, log=print):
        self.w, self.m, self.E = world, cmap, ego
        self.radius, self.cross_period, self.keep_front = radius, cross_period, keep_front
        self.on_road, self.log = on_road, log
        self.rng = random.Random(seed)
        self.road_wps = [p for p in cmap.generate_waypoints(6.0) if p.lane_type == DRIVING and not p.is_junction]
        self.bps = list(world.get_blueprint_library().filter("walker.pedestrian.*"))
        self.S = []
        for _ in range(n * 4):
            if len(self.S) >= n:
                break
            st = self._spawn(15.0)
            if st:
                self.S.append(st)
        self.n_cross = 0

    @property
    def actors(self):
        return [s["a"] for s in self.S]

    def _near_wp(self, dmin):
        e = self.E.get_location()
        for _ in range(400):
            wp = self.rng.choice(self.road_wps)
            d = wp.transform.location.distance(e)
            if dmin <= d <= self.radius:
                return wp
        return None

    def _spawn(self, dmin):
        wp = self._near_wp(dmin)
        if wp is None:
            return None
        off = self.rng.uniform(1.2, 2.2)
        side = self.rng.choice((1, -1))
        loc = edge_pt(self.m, wp, side, off, self.on_road)
        bp = self.rng.choice(self.bps)
        if bp.has_attribute("is_invincible"):
            bp.set_attribute("is_invincible", "false")
        bp.set_attribute("role_name", "campus_walker")
        a = self.w.try_spawn_actor(bp, carla.Transform(carla.Location(loc.x, loc.y, loc.z + 1.0)))
        if a is None:
            return None
        return dict(a=a, wp=wp, off=off, side=side, dirn=self.rng.choice((1, -1)), mode="walk", tgt=None,
                    v=self.rng.uniform(1.0, 1.5), pause=0.0, last=(loc.x, loc.y), still=0.0, road_t=0.0)

    def _relocate(self, s, dmin=25.0):
        wp = self._near_wp(dmin)
        if wp is None:
            return
        s["wp"], s["mode"], s["off"] = wp, "walk", self.rng.uniform(1.2, 2.2)
        loc = edge_pt(self.m, wp, s["side"], s["off"], self.on_road)
        s["a"].set_location(carla.Location(loc.x, loc.y, loc.z + 1.0))

    def step(self, dt):
        e = self.E.get_location()
        for s in self.S:
            a = s["a"]
            try:
                q = a.get_location()
            except RuntimeError:
                continue
            if q.distance(e) > 1.8 * self.radius:
                self._relocate(s)
                continue
            if s["pause"] > 0.0:
                s["pause"] -= dt
                a.apply_control(carla.WalkerControl(direction=carla.Vector3D(0, 0, 0), speed=0.0))
                continue
            if s["mode"] == "walk":
                tgt = edge_pt(self.m, s["wp"], s["side"], s["off"], self.on_road)
                if math.hypot(tgt.x - q.x, tgt.y - q.y) < 1.2:
                    nxt = s["wp"].next(2.0) if s["dirn"] > 0 else s["wp"].previous(2.0)
                    nxt = [p for p in nxt if p.lane_type == DRIVING]
                    if not nxt:
                        s["dirn"] *= -1
                    else:
                        s["wp"] = self.rng.choice(nxt)
                    # 가끔 길을 건넘 (교차로 안·셔틀 바로 앞이면 안 건넘)
                    if (not s["wp"].is_junction and self.rng.random() < 2.0 / (max(self.cross_period, 1.0) * s["v"])
                            and not ahead_of(self.E, q, self.keep_front, 8.0)):
                        s["side"] = -s["side"]                 # 길 건너편 길가로 (차도 끝까지 직각으로)
                        s["mode"], s["tgt"] = "cross", edge_pt(self.m, s["wp"], s["side"], s["off"], self.on_road)
                        self.n_cross += 1
                    elif self.rng.random() < 0.01:
                        s["pause"] = self.rng.uniform(2.0, 6.0)      # 잠깐 멈춰 섬 (길가에서)
                    tgt = edge_pt(self.m, s["wp"], s["side"], s["off"], self.on_road) if s["mode"] == "walk" else s["tgt"]
            else:
                tgt = s["tgt"]
                if math.hypot(tgt.x - q.x, tgt.y - q.y) < 1.0:
                    s["mode"] = "walk"
            dx, dy = tgt.x - q.x, tgt.y - q.y
            n = math.hypot(dx, dy) or 1.0
            sp = s["v"] * (1.15 if s["mode"] == "cross" else 1.0)
            a.apply_control(carla.WalkerControl(direction=carla.Vector3D(dx / n, dy / n, 0.0), speed=sp))
            # 막힘(나무·벽 등)으로 10 s 못 움직이면 다음 자리로
            moved = math.hypot(q.x - s["last"][0], q.y - s["last"][1])
            s["still"] = s["still"] + dt if moved < 0.05 * dt * 10 else 0.0
            s["last"] = (q.x, q.y)
            if s["still"] > 10.0:
                s["still"] = 0.0
                self._relocate(s, 15.0)
            # 안전장치: 건너는 중이 아닌데 셔틀 앞 차도 위에 오래 있으면 길가로 옮김
            if self.on_road is not None and s["mode"] == "walk" and ahead_of(self.E, q, 30.0, 6.0) and self.on_road(self.m, q):
                s["road_t"] += dt
                if s["road_t"] > 4.0:
                    loc = edge_pt(self.m, s["wp"], s["side"], s["off"], self.on_road)
                    a.set_location(carla.Location(loc.x, loc.y, loc.z + 1.0))
                    s["road_t"] = 0.0
                    self.log(f"walker {a.id} put back on the roadside", flush=True)
            else:
                s["road_t"] = 0.0

    def debug(self, k=3):
        out = []
        for s in self.S:
            try:
                q = s["a"].get_location()
            except RuntimeError:
                continue
            if self.on_road is not None and self.on_road(self.m, q):
                tgt = edge_pt(self.m, s["wp"], s["side"], s["off"], self.on_road) if s["mode"] == "walk" else s["tgt"]
                out.append(f'{s["a"].id} {s["mode"]} lane {s["wp"].road_id}/{s["wp"].lane_id} side {s["side"]:+d} '
                           f'wp_d {s["wp"].transform.location.distance(q):.1f} tgt_d {tgt.distance(q):.1f} tgt_on_road {self.on_road(self.m, tgt)} '
                           f'q ({q.x:.1f},{q.y:.1f}) tgt ({tgt.x:.1f},{tgt.y:.1f}) ctl ({s["a"].get_control().direction.x:.2f},{s["a"].get_control().direction.y:.2f}) '
                           f'pause {s["pause"]:.1f}')
        return out[:k]

    def destroy_ids(self):
        return [s["a"].id for s in self.S]
