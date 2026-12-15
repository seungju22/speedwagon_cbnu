#!/usr/bin/env python3
# 12/16 sungju: probe - can we paint building cubes at runtime? (ASCII only)
import math, sys, time
import carla

CUBE = "/Game/Carla/Static/Ground/GroundCube.GroundCube"
cl = carla.Client("localhost", 2000)
cl.set_timeout(20.0)
w = cl.get_world()
w.wait_for_tick(10.0)
ego = [v for v in w.get_actors().filter("vehicle.*") if v.attributes.get("role_name") == "ego_vehicle"]
if not ego:
    sys.exit("ego_vehicle not found")
tf = ego[0].get_transform()
f, r = tf.get_forward_vector(), tf.get_right_vector()
print("API has apply_color_texture_to_object:", hasattr(w, "apply_color_texture_to_object"))
n0 = set(w.get_names_of_all_objects())
print("objects in level:", len(n0))
print("sample names:", sorted(n for n in n0 if "ube" in n or "Mesh" in n)[:8])
bp = w.get_blueprint_library().find("static.prop.mesh")
bp.set_attribute("mesh_path", CUBE)
bp.set_attribute("scale", "6.0")


def tex(base, win, glass=False, n=64):
    t = carla.TextureColor(n, n)
    for y in range(n):
        for x in range(n):
            c = base
            if glass:
                if x % 16 in (0, 1) or y % 32 in (0, 1):
                    c = win
            elif 8 <= x % 32 <= 23 and 18 <= y <= 44:
                c = win
            t.set(x, y, carla.Color(*c))
    return t


looks = [("red brick", tex((150, 62, 45, 255), (45, 55, 70, 255))),
         ("ivory dorm", tex((226, 214, 186, 255), (70, 80, 95, 255))),
         ("blue glass", tex((90, 130, 160, 255), (210, 215, 220, 255), glass=True))]
actors = []
for i, (label, t) in enumerate(looks):
    loc = tf.location + f * (8.0 + 8.0 * i) + r * 6.0
    loc.z = tf.location.z + 3.0
    a = w.try_spawn_actor(bp, carla.Transform(loc, carla.Rotation(yaw=tf.rotation.yaw)))
    if a is None:
        print("spawn failed", label)
        continue
    w.wait_for_tick(5.0)
    n1 = set(w.get_names_of_all_objects())
    new = sorted(n1 - n0)
    n0 = n1
    print(f"{label}: actor {a.id}, new object names {new[:5]}")
    ok = False
    for name in new:
        try:
            w.apply_color_texture_to_object(name, carla.MaterialParameter.Diffuse, t)
            ok = True
        except Exception as e:
            print("  paint failed", name, e)
    print("  painted" if ok else "  NOT painted")
    actors.append(a)
print("look at the CARLA window: 3 cubes 14 m right of the shuttle. removing in 90 s")
try:
    for _ in range(90):
        w.wait_for_tick(5.0)
        time.sleep(1.0)
finally:
    for a in actors:
        a.destroy()
    print("removed")
