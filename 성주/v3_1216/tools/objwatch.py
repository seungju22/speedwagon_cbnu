#!/usr/bin/env python3
# 12/15 sungju: watch perception objects near ego (inside i1_aw). Ctrl+C to stop.
import math, time, rclpy
from rclpy.node import Node
from autoware_perception_msgs.msg import PredictedObjects
from nav_msgs.msg import Odometry

class W(Node):
    def __init__(self):
        super().__init__("objwatch")
        self.ego = None
        self.seen = {}
        self.t0 = time.time()
        self.create_subscription(Odometry, "/localization/kinematic_state", self.on_odom, 10)
        self.create_subscription(PredictedObjects, "/perception/object_recognition/objects", self.on_obj, 10)
        self.f = open("/tmp/objwatch.log", "a")

    def on_odom(self, m):
        p = m.pose.pose
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        self.ego = (p.position.x, p.position.y, yaw, m.twist.twist.linear.x)

    def on_obj(self, m):
        if self.ego is None:
            return
        x, y, yaw, v = self.ego
        c, s = math.cos(yaw), math.sin(yaw)
        for o in m.objects:
            pp = o.kinematics.initial_pose_with_covariance.pose
            dx, dy = pp.position.x - x, pp.position.y - y
            fwd, lat = dx * c + dy * s, -dx * s + dy * c
            if not (0 < fwd < 35 and abs(lat) < 8):
                continue
            oyaw = 2 * math.atan2(pp.orientation.z, pp.orientation.w)
            tw = o.kinematics.initial_twist_with_covariance.twist.linear
            vx = tw.x * math.cos(oyaw) - tw.y * math.sin(oyaw)
            vy = tw.x * math.sin(oyaw) + tw.y * math.cos(oyaw)
            vlat = -vx * s + vy * c
            oid = bytes(o.object_id.uuid).hex()[:6]
            lab = max(o.classification, key=lambda k: k.probability).label if o.classification else 0
            d = o.shape.dimensions
            new = "NEW " if oid not in self.seen else "    "
            self.seen[oid] = 1
            line = (f"{time.time() - self.t0:7.2f} {new}{oid} fwd={fwd:5.1f} lat={lat:5.1f} "
                    f"spd={math.hypot(vx, vy):4.2f} vlat={vlat:5.2f} lab={lab} "
                    f"size={d.x:.1f}x{d.y:.1f}x{d.z:.1f} ego={v * 3.6:4.1f}km/h")
            print(line, flush=True)
            self.f.write(line + "\n")
        self.f.flush()

rclpy.init()
rclpy.spin(W())
