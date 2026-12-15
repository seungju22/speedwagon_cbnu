#!/usr/bin/env python3
# 12/16 sungju: preview CARLA building meshes next to the shuttle for 90 s (ASCII only)
import sys, time
import carla
cl = carla.Client("localhost", 2000); cl.set_timeout(20.0)
w = cl.get_world(); w.wait_for_tick(10.0)
ego = [v for v in w.get_actors().filter("vehicle.*") if v.attributes.get("role_name") == "ego_vehicle"]
if not ego:
    sys.exit("ego_vehicle not found")
tf = ego[0].get_transform(); f, r = tf.get_forward_vector(), tf.get_right_vector()
meshes = ["/Game/Carla/Static/Buildings/Apartment03/Apartment03.Apartment03",
          "/Game/Carla/Static/Buildings/House01/House01.House01",
          "/Game/Carla/Static/Buildings/House02/House02.House02"]
bp = w.get_blueprint_library().find("static.prop.mesh")
acts = []
for i, m in enumerate(meshes):
    b = w.get_blueprint_library().find("static.prop.mesh")
    b.set_attribute("mesh_path", m); b.set_attribute("scale", "1.0")
    loc = tf.location + f * (35.0 + 25.0 * i)
    a = w.try_spawn_actor(b, carla.Transform(carla.Location(loc.x, loc.y, tf.location.z), carla.Rotation(yaw=tf.rotation.yaw + 90)))
    print(m.split("/")[-1], "OK" if a else "spawn FAILED")
    if a:
        acts.append(a)
print("buildings right of the shuttle for 90 s (Ctrl+C to remove now)")
try:
    for _ in range(90):
        w.wait_for_tick(5.0); time.sleep(1.0)
except KeyboardInterrupt:
    pass
finally:
    for a in acts:
        a.destroy()
    print("removed")
