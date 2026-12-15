#!/usr/bin/env python3
# 12/15 sungju: camera-LiDAR fusion + early slow-down for persons (ASCII only). needs fix_1215c.py first
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "class CamFusion" in s:
    print("already patched"); sys.exit(0)
if "class VelEst" not in s:
    print("apply fix_1215c.py first"); sys.exit(1)

CLS = '''
class CamFusion:
    """[sungju 12/15] give LiDAR objects a class from the front camera (cam_yolo.py -> UDP JSON with bearings)"""
    MAP = {"person": "pedestrian", "bicycle": "bicycle", "motorcycle": "motorcycle",
           "car": "car", "bus": "bus", "truck": "truck"}

    def __init__(self, port=47555, cam_fwd=4.3, max_age=0.5, keep_s=1.5, tol_deg=3.0):
        import socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", port))
        self.sock.setblocking(False)
        self.cam_fwd, self.max_age, self.keep_s, self.tol = cam_fwd, max_age, keep_s, tol_deg
        self.dets, self.t_det, self.labels, self.n_msg, self.ann = [], -1e9, [], 0, {}

    def poll(self, now):
        while True:
            try:
                data = self.sock.recv(65535)
            except (BlockingIOError, OSError):
                break
            try:
                self.dets = json.loads(data.decode()).get("dets", [])
                self.t_det = now
                self.n_msg += 1
            except ValueError:
                pass

    def apply(self, objs, ego, now):
        self.poll(now)
        x, y, yaw, _ = ego
        c, s = math.cos(yaw), math.sin(yaw)
        cx, cy = x + self.cam_fwd * c, y + self.cam_fwd * s
        new = []
        if now - self.t_det < self.max_age:
            geo = []
            for o in objs:
                dx, dy = o.x - cx, o.y - cy
                fwd, lat = dx * c + dy * s, -dx * s + dy * c
                if fwd > 0.5:
                    geo.append((o, fwd, math.degrees(math.atan2(lat, fwd)), math.degrees(math.atan2(o.r, fwd))))
            for d in self.dets:
                cls = self.MAP.get(d.get("cls"))
                if cls is None:
                    continue
                best = None
                for o, fwd, b, w in geo:
                    if d["b_r"] - self.tol - w <= b <= d["b_l"] + self.tol + w:
                        if best is None or fwd < best[1]:
                            best = (o, fwd)
                if best is not None:
                    o = best[0]
                    if o.cls == "unknown":
                        o.cls = cls
                        o.cam = True
                        if now - self.ann.get(o.id, -1e9) > 5.0:
                            self.ann[o.id] = now
                            new.append((o.id, cls))
                    self.labels.append((o.x, o.y, cls, now))
        self.labels = [l for l in self.labels if now - l[3] < self.keep_s]
        for o in objs:
            if o.cls != "unknown":
                continue
            for lx, ly, lc, lt in reversed(self.labels):
                if math.hypot(o.x - lx, o.y - ly) < 1.5:
                    o.cls = lc
                    o.cam = True
                    self.labels.append((o.x, o.y, lc, lt))
                    break
        return new


def run_ros():'''

PED = '''            # [sungju 12/15] person (camera label) near the road ahead: slow down early even if not walking toward us
            if o.cls == "pedestrian" and getattr(o, "cam", False) and so > s_e and abs(lo) - ext_lat <= c.get("ped_zone", 4.0):
                g0 = so - s_e - c["front_offset"] - ext_lon
                if 0.0 < g0 <= c.get("ped_look", 25.0):
                    pcap = min(c.get("ped_kmh", 10.0) / 3.6, worst[1])
                    if worst[0] < 1 or (worst[0] == 1 and pcap < worst[1]):
                        worst = (1, pcap, float("inf"), g0, o.id)
            for ttc_r, ttc, gap, in_lane in cand:'''

NODE = '''            if not hasattr(self, "camf"):
                self.camf = None
                try:
                    self.camf = CamFusion()
                    self.get_logger().info("[CAM] listening for camera detections on udp 127.0.0.1:47555")
                except OSError as e:
                    self.get_logger().warn(f"[CAM] fusion off: {e}")
                for k, v in (("ped_zone", 4.0), ("ped_look", 25.0), ("ped_kmh", 10.0), ("cam_fusion", 1)):
                    self.sup.c.setdefault(k, v)
            if self.camf is not None and self.ego is not None and self.sup.c.get("cam_fusion", 1):
                for oid, cls in self.camf.apply(out, self.ego, time.monotonic()):
                    self.event("CAM", f"{oid} -> {cls}")
            self.real_objs = out
'''

for old in ("\ndef run_ros():", "            for ttc_r, ttc, gap, in_lane in cand:", "            self.real_objs = out\n"):
    if s.count(old) != 1:
        print("ANCHOR FAIL", s.count(old), repr(old)); sys.exit(1)
shutil.copy(p, p + ".bak1215d")
s = s.replace("\ndef run_ros():", CLS, 1)
s = s.replace("            for ttc_r, ttc, gap, in_lane in cand:", PED, 1)
s = s.replace("            self.real_objs = out\n", NODE, 1)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
