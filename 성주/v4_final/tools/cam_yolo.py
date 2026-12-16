#!/usr/bin/env python3
# 12/15 sungju: front camera on the ego shuttle + YOLOv8 detection window (ASCII only)
# usage: ~/sj/venv-cam/bin/python ~/sj/cam_yolo.py [--res 640x360] [--fov 90] [--conf 0.35] [--pos 0,0]
# keys: q or Esc = quit (camera actor is removed)
import argparse, json, math, queue, signal, socket, time
import numpy as np
import cv2
import carla
from ultralytics import YOLO

ap = argparse.ArgumentParser()
ap.add_argument("--res", default="640x360")
ap.add_argument("--fov", type=float, default=90.0)
ap.add_argument("--conf", type=float, default=0.35)
ap.add_argument("--x", type=float, default=2.6, help="camera forward of vehicle center (m)")
ap.add_argument("--z", type=float, default=2.3, help="camera height (m)")
ap.add_argument("--pitch", type=float, default=-6.0)
ap.add_argument("--pos", default="0,0", help="window position x,y on screen")
ap.add_argument("--scale", type=float, default=1.0, help="window scale")
ap.add_argument("--model", default="yolov8n.pt")
ap.add_argument("--udp", default="127.0.0.1:47555")
a = ap.parse_args()
W, H = map(int, a.res.split("x"))
CLASSES = {0: "person", 1: "bicycle", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck"}
COLORS = {"person": (0, 0, 255), "bicycle": (0, 200, 255), "motorcycle": (0, 200, 255),
          "car": (255, 160, 0), "bus": (255, 0, 200), "truck": (255, 0, 200)}
FX = W / (2.0 * math.tan(math.radians(a.fov) / 2.0))

stop = [False]
signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))

print("loading model", a.model, flush=True)
model = YOLO(a.model)
model.predict(np.zeros((H, W, 3), np.uint8), verbose=False, device=0)
dev = "gpu" if str(model.device).startswith("cuda") else str(model.device)
print("model on", dev, flush=True)

cl = carla.Client("localhost", 2000)
cl.set_timeout(20.0)
world = cl.get_world()
ego = None
print("waiting for ego_vehicle ...", flush=True)
while ego is None and not stop[0]:
    for v in world.get_actors().filter("vehicle.*"):
        if v.attributes.get("role_name") == "ego_vehicle":
            ego = v
    if ego is None:
        time.sleep(1.0)
if stop[0]:
    raise SystemExit(0)

bp = world.get_blueprint_library().find("sensor.camera.rgb")
bp.set_attribute("image_size_x", str(W))
bp.set_attribute("image_size_y", str(H))
bp.set_attribute("fov", str(a.fov))
bp.set_attribute("sensor_tick", "0.1")
if bp.has_attribute("role_name"):
    bp.set_attribute("role_name", "sj_front_cam")
cam = world.spawn_actor(bp, carla.Transform(carla.Location(x=a.x, z=a.z), carla.Rotation(pitch=a.pitch)), attach_to=ego)
q = queue.Queue(maxsize=2)


def on_img(img):
    arr = np.frombuffer(img.raw_data, dtype=np.uint8).reshape(img.height, img.width, 4)[:, :, :3].copy()
    if q.full():
        try:
            q.get_nowait()
        except queue.Empty:
            pass
    q.put((img.frame, img.timestamp, arr))


cam.listen(on_img)
ux, up = a.udp.split(":")
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
WIN = "SPEEDWAGON front camera (YOLOv8)"
cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
cv2.resizeWindow(WIN, int(W * a.scale), int(H * a.scale))
px, py = map(int, a.pos.split(","))
cv2.moveWindow(WIN, px, py)
print("camera attached to ego id", ego.id, "- window open. q/Esc to quit", flush=True)

fps, t_last = 0.0, time.time()
try:
    while not stop[0]:
        try:
            frame, ts, img = q.get(timeout=1.0)
        except queue.Empty:
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            continue
        r = model.predict(img, conf=a.conf, classes=list(CLASSES), verbose=False, imgsz=640, device=0)[0]
        dets = []
        for b in r.boxes:
            c = int(b.cls[0])
            name = CLASSES.get(c)
            if name is None:
                continue
            x1, y1, x2, y2 = [int(v) for v in b.xyxy[0].tolist()]
            conf = float(b.conf[0])
            th = math.atan2(y2 - H / 2.0, FX) + math.radians(-a.pitch)   # [sungju 12/15e] flat-ground distance
            dist = a.z / math.tan(th) if th > 0.02 else None
            bl = math.degrees(math.atan2(W / 2.0 - x1, FX))
            br = math.degrees(math.atan2(W / 2.0 - x2, FX))
            dets.append({"cls": name, "conf": round(conf, 2), "b_l": round(bl, 1), "b_r": round(br, 1),
                         "b_c": round((bl + br) / 2.0, 1), "box": [x1, y1, x2, y2],
                         "d": round(dist, 1) if dist and dist < 80 else None})
            col = COLORS.get(name, (0, 255, 0))
            cv2.rectangle(img, (x1, y1), (x2, y2), col, 2)
            lab = f"{name} {conf:.2f}" + (f" {dist:.0f}m" if dist and dist < 80 else "")
            (tw, th), _ = cv2.getTextSize(lab, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(img, (x1, max(0, y1 - th - 6)), (x1 + tw + 4, y1), col, -1)
            cv2.putText(img, lab, (x1 + 2, y1 - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        try:
            sock.sendto(json.dumps({"t": time.time(), "sim_t": ts, "frame": frame, "fov": a.fov,
                                    "cam_x": a.x, "dets": dets}).encode(), (ux, int(up)))
        except OSError:
            pass
        now = time.time()
        fps = 0.9 * fps + 0.1 * (1.0 / max(now - t_last, 1e-3))
        t_last = now
        v = ego.get_velocity()
        kmh = 3.6 * math.sqrt(v.x * v.x + v.y * v.y + v.z * v.z)
        n_p = sum(1 for d in dets if d["cls"] == "person")
        info = f"YOLOv8n {dev}  {fps:4.1f} fps  ego {kmh:4.1f} km/h  objects {len(dets)}  persons {n_p}"
        cv2.rectangle(img, (0, 0), (W, 22), (0, 0, 0), -1)
        cv2.putText(img, info, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(WIN, img)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            break
finally:
    try:
        cam.stop()
        cam.destroy()
        print("camera removed", flush=True)
    except Exception as e:
        print("camera remove error:", e)
    cv2.destroyAllWindows()
