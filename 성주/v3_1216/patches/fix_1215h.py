#!/usr/bin/env python3
# 12/15 sungju: slow earlier/more near persons (look 35 m, 7 km/h) + camera-only person in the lane -> gentle stop too (ASCII only)
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/15h" in s:
    print("already patched"); sys.exit(0)
pairs = [
    ('                    if o.src == "real" and (abs(lo) - ext_lat <= hw or (toward and abs(lo) - ext_lat <= c.get("ped_near", 3.0))):\n',
     '                    # [sungju 12/15h] camera-only person already inside the lane also gets the gentle stop\n'
     '                    if (o.src == "real" and (abs(lo) - ext_lat <= hw or (toward and abs(lo) - ext_lat <= c.get("ped_near", 3.0)))) \\\n'
     '                            or (o.src == "cam" and abs(lo) - ext_lat <= hw):\n'),
    ('("ped_zone", 4.0), ("ped_look", 25.0), ("ped_kmh", 10.0)',
     '("ped_zone", 4.0), ("ped_look", 35.0), ("ped_kmh", 7.0)'),
]
for old, new in pairs:
    if s.count(old) != 1:
        print("ANCHOR FAIL", s.count(old), repr(old[:60])); sys.exit(1)
shutil.copy(p, p + ".bak1215h")
for old, new in pairs:
    s = s.replace(old, new, 1)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
