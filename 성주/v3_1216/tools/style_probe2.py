#!/usr/bin/env python3
# 12/16 sungju: probe 2 - other cube meshes + colored floor bands (ASCII only)
import sys, time
import carla
cl = carla.Client("localhost", 2000); cl.set_timeout(20.0)
w = cl.get_world(); w.wait_for_tick(10.0)
ego = [v for v in w.get_actors().filter("vehicle.*") if v.attributes.get("role_name") == "ego_vehicle"]
if not ego:
    sys.exit("ego_vehicle not found")
tf = ego[0].get_transform(); f, r = tf.get_forward_vector(), tf.get_right_vector()
red = carla.TextureColor(8, 8)
for y in range(8):
    for x in range(8):
        red.set(x, y, carla.Color(170, 40, 30, 255))
tests = [("SideWalkCube", "/Game/Carla/Static/SideWalk/SideWalkCube.SideWalkCube", 6.0),
         ("EngineCube", "/Engine/BasicShapes/Cube.Cube", 6.0),
         ("GroundCube+bands", "/Game/Carla/Static/Ground/GroundCube.GroundCube", 6.0)]
n0 = set(w.get_names_of_all_objects()); actors = []
for i, (label, path, sc) in enumerate(tests):
    bp = w.get_blueprint_library().find("static.prop.mesh")
    bp.set_attribute("mesh_path", path); bp.set_attribute("scale", str(sc))
    loc = tf.location + f * (8.0 + 8.0 * i) + r * 6.0; loc.z = tf.location.z + 3.0
    a = w.try_spawn_actor(bp, carla.Transform(loc, carla.Rotation(yaw=tf.rotation.yaw)))
    if a is None:
        print(label, "spawn failed"); continue
    actors.append(a); w.wait_for_tick(5.0)
    n1 = set(w.get_names_of_all_objects()); new = sorted(n1 - n0); n0 = n1
    if label != "GroundCube+bands":
        for name in new:
            try:
                w.apply_color_texture_to_object(name, carla.MaterialParameter.Diffuse, red)
            except Exception as e:
                print(label, "paint error", e)
        print(label, "painted red", new[:2])
    else:
        h = sc / 2.0
        corners = [loc + f * dx + r * dy for dx, dy in ((-h, -h), (h, -h), (h, h), (-h, h))]
        for zz, col, th in ((loc.z - 1.2, carla.Color(40, 50, 70), 0.6), (loc.z + 0.8, carla.Color(40, 50, 70), 0.6),
                            (loc.z + h + 0.05, carla.Color(150, 45, 35), 0.4)):
            for k in range(4):
                p, q = corners[k], corners[(k + 1) % 4]
                w.debug.draw_line(carla.Location(p.x, p.y, zz), carla.Location(q.x, q.y, zz), thickness=th, color=col, life_time=60.0)
        w.debug.draw_string(carla.Location(loc.x, loc.y, loc.z + h + 2.0), "N12 Library", color=carla.Color(255, 255, 255), life_time=60.0)
        print(label, "bands + label drawn")
print("3 cubes right of the shuttle: 1 SideWalkCube red?, 2 EngineCube red?, 3 GroundCube with dark bands + label. 60 s")
try:
    for _ in range(60):
        w.wait_for_tick(5.0); time.sleep(1.0)
finally:
    for a in actors:
        a.destroy()
    print("removed")
