#!/usr/bin/env python3
# 12/15 sungju: recovery - move the ego shuttle onto a lane in CARLA (map coords like Autoware/RViz).
# usage: ~/campus_mobility_sim/.venv-carla/bin/python ~/sj/teleport_ego.py X Y YAW_DEG
import math, sys
import carla

x, y, yaw = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
cl = carla.Client("localhost", 2000)
cl.set_timeout(10.0)
w = cl.get_world()
cmap = w.get_map()
ego = [v for v in w.get_actors().filter("vehicle.*") if v.attributes.get("role_name") == "ego_vehicle"]
if not ego:
    sys.exit("ego_vehicle not found")
ego = ego[0]
want = -yaw
wp = cmap.get_waypoint(carla.Location(x=x, y=-y, z=0.5), project_to_road=True, lane_type=carla.LaneType.Driving)
cands = [c for c in (wp, wp.get_left_lane(), wp.get_right_lane()) if c is not None and c.lane_type == carla.LaneType.Driving]


def adiff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


best = min(cands, key=lambda c: adiff(c.transform.rotation.yaw, want))
if adiff(best.transform.rotation.yaw, want) > 45:
    sys.exit(f"no lane near ({x},{y}) facing {yaw} deg (best {-best.transform.rotation.yaw:.0f} deg) - not moved")
tf = best.transform
tf.location.z += 0.5
ego.set_target_velocity(carla.Vector3D(0, 0, 0))
ego.set_target_angular_velocity(carla.Vector3D(0, 0, 0))
ego.set_transform(tf)
print(f"moved ego to map ({tf.location.x:.1f}, {-tf.location.y:.1f}) yaw {-tf.rotation.yaw:.0f} deg "
      f"(road {best.road_id} lane {best.lane_id})")
