#!/usr/bin/env python3
# 12/16 sungju: smoother U-turn wait (ASCII only)
#  usage: python3 fix_1216o.py <safety_supervisor.py> <shuttle/core.py>
import sys, shutil
sv, core = sys.argv[1], sys.argv[2]

def patch(p, tag, pairs):
    s = open(p, encoding="utf-8").read()
    if tag in s:
        print("already patched:", p); return
    for old, new in pairs:
        if s.count(old) != 1:
            print("ANCHOR FAIL", p, s.count(old), repr(old[:60])); sys.exit(1)
    shutil.copy(p, p + ".bak1216o")
    for old, new in pairs:
        s = s.replace(old, new, 1)
    open(p, "w", encoding="utf-8").write(s)
    print("patched OK:", p)

patch(sv, "sungju 12/16o", [
    ("            self._acc = 4.0 if (d.tier >= 3 or jh_kmh is not None) else min(4.0, max(1.2, 1.5 * areq))\n",
     "            # [sungju 12/16o] judgement hold (U-turn wait) stops gently; EMERGENCY stays hard\n"
     "            self._acc = 4.0 if d.tier >= 3 else (1.5 if (jh_kmh is not None and d.tier < 2) else min(4.0, max(1.2, 1.5 * areq)))\n"),
])
patch(core, "sungju 12/16o", [
    ("        if judged:\n            g[\"clear_t\"] = 0.0\n",
     "        g[\"seen_t\"] = (g.get(\"seen_t\", 0.0) + dt) if judged else 0.0   # [sungju 12/16o] debounce cluster flicker\n"
     "        if judged and not self.hold_on and g[\"seen_t\"] < getattr(P, \"UTURN_SEEN_SEC\", 0.5):\n"
     "            judged = []\n"
     "        if judged:\n            g[\"clear_t\"] = 0.0\n"),
])
