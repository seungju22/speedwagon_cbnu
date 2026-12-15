#!/usr/bin/env python3
# 12/15 sungju: (1) HOLD releases when nothing needs a stop any more (CAUTION is not a stop reason)
# (2) person yield: stop point 7.5 m (outside Autoware obstacle_stop margin), gentler 0.6 m/s2, starts earlier
# (3) BRAKE decel request firm enough that Autoware actually follows our curve (>=1.2 m/s2, jerk -3) (ASCII only)
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/15i" in s:
    print("already patched"); sys.exit(0)
pairs = [
    ('                if self.hold and (d.tier < 1 or d.gap > c["standoff"] + 4.0):\n',
     '                if self.hold and (d.tier < 2 or d.gap > c["standoff"] + 4.0):   # [sungju 12/15i] CAUTION is not a stop reason\n'),
    ('("ped_zone", 4.0), ("ped_look", 35.0), ("ped_kmh", 7.0), ("cam_fusion", 1)',
     '("ped_zone", 4.0), ("ped_look", 35.0), ("ped_kmh", 7.0), ("cam_fusion", 1), ("ped_stand", 7.5), ("ped_a", 0.6)'),
    ('else min(4.0, max(1.0, 1.4 * areq))\n',
     'else min(4.0, max(1.2, 1.5 * areq))\n'),
    ('                    m.constraints.min_jerk = -6.0 if acc >= 3.5 else -2.0\n',
     '                    m.constraints.min_jerk = -6.0 if acc >= 3.5 else -3.0\n'),
]
for old, new in pairs:
    if s.count(old) != 1:
        print("ANCHOR FAIL", s.count(old), repr(old[:60])); sys.exit(1)
shutil.copy(p, p + ".bak1215i")
for old, new in pairs:
    s = s.replace(old, new, 1)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
