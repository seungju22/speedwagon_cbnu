#!/usr/bin/env python3
# 12/15 sungju: camera distance gate + camera-only person objects (slow-down only) (ASCII only)
# usage: python3 fix_1215e.py <safety_supervisor.py> <cam_yolo.py>
import sys, shutil
sv, cam = sys.argv[1], sys.argv[2]

def patch(p, tag, pairs):
    s = open(p, encoding="utf-8").read()
    if tag in s:
        print("already patched:", p); return
    for old, new in pairs:
        if s.count(old) != 1:
            print("ANCHOR FAIL", p, s.count(old), repr(old[:60])); sys.exit(1)
    shutil.copy(p, p + ".bak1215e")
    for old, new in pairs:
        s = s.replace(old, new, 1)
    open(p, "w", encoding="utf-8").write(s)
    print("patched OK:", p)

patch(sv, "sungju 12/15e", [
    ("                    if d[\"b_r\"] - self.tol - w <= b <= d[\"b_l\"] + self.tol + w:\n",
     "                    if d.get(\"d\") and abs(fwd - d[\"d\"]) > max(3.0, 0.35 * d[\"d\"]):\n"
     "                        continue          # [sungju 12/15e] camera ground distance must roughly agree\n"
     "                    if d[\"b_r\"] - self.tol - w <= b <= d[\"b_l\"] + self.tol + w:\n"),
    ("                if best is not None:\n                    o = best[0]\n",
     "                if best is None and cls == \"pedestrian\" and d.get(\"d\") and d[\"d\"] < 40.0:\n"
     "                    rb = math.radians(d[\"b_c\"])\n"
     "                    f2, l2 = d[\"d\"] * math.cos(rb), d[\"d\"] * math.sin(rb)\n"
     "                    co = Obj(id=\"cam%d\" % len(new), x=cx + f2 * c - l2 * s, y=cy + f2 * s + l2 * c,\n"
     "                             r=0.4, cls=\"pedestrian\", src=\"cam\")\n"
     "                    co.cam = True\n"
     "                    objs.append(co)\n"
     "                    if now - self.ann.get(\"cam\", -1e9) > 30.0:\n"
     "                        self.ann[\"cam\"] = now\n"
     "                        new.append((\"cam-only\", \"pedestrian d=%.1fm\" % d[\"d\"]))\n"
     "                if best is not None:\n                    o = best[0]\n"),
    ("            # [sungju 12/15] person (camera label) near the road ahead",
     "            if o.src == \"cam\":\n"
     "                cand = []         # [sungju 12/15e] camera-only position is rough: never brake on it, only slow down\n"
     "            # [sungju 12/15] person (camera label) near the road ahead"),
])

patch(cam, "sungju 12/15e", [
    ("            conf = float(b.conf[0])\n",
     "            conf = float(b.conf[0])\n"
     "            th = math.atan2(y2 - H / 2.0, FX) + math.radians(-a.pitch)   # [sungju 12/15e] flat-ground distance\n"
     "            dist = a.z / math.tan(th) if th > 0.02 else None\n"),
    ("\"b_c\": round((bl + br) / 2.0, 1), \"box\": [x1, y1, x2, y2]})",
     "\"b_c\": round((bl + br) / 2.0, 1), \"box\": [x1, y1, x2, y2],\n"
     "                         \"d\": round(dist, 1) if dist and dist < 80 else None})"),
    ("            lab = f\"{name} {conf:.2f}\"\n",
     "            lab = f\"{name} {conf:.2f}\" + (f\" {dist:.0f}m\" if dist and dist < 80 else \"\")\n"),
])
