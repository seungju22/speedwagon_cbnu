#!/usr/bin/env python3
# 12/16 sungju: shortest-route fixes from test drive (needs fix_1215k.py) (ASCII only)
import re, sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/16l" in s:
    print("already patched"); sys.exit(0)
if "sungju 12/15k" not in s:
    print("apply fix_1215k.py first"); sys.exit(1)
ON = ('{"3-1": ["4"], "3-2": ["4"], "3-5": ["4"], "3-6": ["4"], "6-2": ["1"], '
      '"1-4": ["2"], "6-4": ["3"], "5-4": ["3"]}')
s2, n1 = re.subn(r"^    DIRECT_ON = .*$",
                 '    DIRECT_ON = ' + ON + '  # [sungju 12/16l] stops kept as vias on shortest legs\n'
                 '    DIRECT_XY = {"3-1": [(512.7, 770.06, 51.3)]}  # [sungju 12/16l] extra via points (road 1333, not parking road 1200)',
                 s, count=1, flags=re.M)
old1 = '        return self.R.waypoints(self.seg_from, wps, key, skip=self.vp_passed)\n'
new1 = ('        pts = self.R.waypoints(self.seg_from, wps, key, skip=self.vp_passed)\n'
        '        if getattr(self.P, "DIRECT_LEGS", "none") == "all":   # [sungju 12/16l] extra via points\n'
        '            leg = (self.cur_key, key, round(self.leg_start_odo, 1))\n'
        '            pts = pts + [tuple(v) for j, v in enumerate(self.P.DIRECT_XY.get(f"{self.cur_key}-{key}", []))\n'
        '                         if leg + (j,) not in getattr(self, "xy_hit", set())]\n'
        '        return pts\n')
old2 = ('    def track_passes(self):\n'
        '        xy = self.pose_xy()\n'
        '        if xy is None:\n'
        '            return\n')
new2 = old2 + ('        if getattr(self.P, "DIRECT_LEGS", "none") == "all" and self.goal_key:   # [sungju 12/16l]\n'
               '            if not hasattr(self, "xy_hit"):\n'
               '                self.xy_hit = set()\n'
               '            for j, (x, y, _) in enumerate(self.P.DIRECT_XY.get(f"{self.cur_key}-{self.goal_key}", [])):\n'
               '                if math.hypot(x - xy[0], y - xy[1]) <= 12.0:\n'
               '                    self.xy_hit.add((self.cur_key, self.goal_key, round(self.leg_start_odo, 1), j))\n')
if n1 != 1 or s2.count(old1) != 1 or s2.count(old2) != 1:
    print("ANCHOR FAIL", n1, s2.count(old1), s2.count(old2)); sys.exit(1)
shutil.copy(p, p + ".bak1216l")
s2 = s2.replace(old1, new1, 1).replace(old2, new2, 1)
open(p, "w", encoding="utf-8").write(s2)
print("patched OK:", p)
