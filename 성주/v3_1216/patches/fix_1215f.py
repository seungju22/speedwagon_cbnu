#!/usr/bin/env python3
# 12/15 sungju: smooth BRAKE - decel limit from the required decel instead of fixed -4 m/s2 (ASCII only)
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/15f" in s:
    print("already patched"); sys.exit(0)
pairs = [
    ("            pub_kmh = None\n",
     "            # [sungju 12/15f] BRAKE: allow only the decel that is really needed (x1.4), 1.0..4.0 m/s2.\n"
     "            # EMERGENCY and judgement hold keep the old hard limit (4.0)\n"
     "            sd = max(d.gap - self.sup.c[\"standoff\"], 0.1)\n"
     "            areq = self.ego[3] ** 2 / (2.0 * sd) if d.gap < 1e8 else 0.0\n"
     "            self._acc = 4.0 if (d.tier >= 3 or jh_kmh is not None) else min(4.0, max(1.0, 1.4 * areq))\n"
     "            pub_kmh = None\n"),
    ("                    m.constraints.min_acceleration = -4.0\n                    m.constraints.min_jerk = -6.0\n",
     "                    acc = getattr(self, \"_acc\", 4.0)\n"
     "                    m.constraints.min_acceleration = -acc\n"
     "                    m.constraints.min_jerk = -6.0 if acc >= 3.5 else -2.0\n"),
    ("d.gap <= c[\"standoff\"] + 1.5 and self.ego[3] < 1.5 and not self.hold",
     "d.gap <= c[\"standoff\"] + 1.5 and self.ego[3] < c.get(\"hold_v\", 0.5) and not self.hold"),
]
for old, new in pairs:
    if s.count(old) != 1:
        print("ANCHOR FAIL", s.count(old), repr(old[:60])); sys.exit(1)
shutil.copy(p, p + ".bak1215f")
for old, new in pairs:
    s = s.replace(old, new, 1)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
