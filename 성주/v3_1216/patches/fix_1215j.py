#!/usr/bin/env python3
# 12/15 sungju: judgement core.py
#  (1) DIRECT_LEGS: verified shortcuts - for these (from,to) pairs send only the goal (no pass-through stop vias),
#      Autoware takes the shortest lanelet route. Env SHUTTLE_DIRECT_LEGS="4-6,3-6" overrides ("" = off).
#  (2) U-turn gate never stops the van within UTURN_COMMIT_M=6 m of the U-turn entry (was 3 m)
# (ASCII only)
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/15j" in s:
    print("already patched"); sys.exit(0)
pairs = [
    ("    UTURN_COMMIT_M = 3.0 ",
     "    DIRECT_LEGS = {(\"4\", \"6\"), (\"3\", \"6\"), (\"2\", \"4\"), (\"5\", \"1\")}   # [sungju 12/15j] verified shortcuts\n"
     "    UTURN_COMMIT_M = 6.0  # [sungju 12/15j] was 3.0: van front (4.7 m ahead of base) must not be in the curve\n"
     "    UTURN_COMMIT_OLD = 3.0 "),
    ("        if target == frm:\n            return self.R.loop_after(frm)[:-1]\n",
     "        if target == frm:\n            return self.R.loop_after(frm)[:-1]\n"
     "        if (frm, target) in getattr(self.P, \"DIRECT_LEGS\", set()):\n"
     "            return []          # [sungju 12/15j] shortcut: goal only, Autoware shortest route\n"),
]
for old, new in pairs:
    if s.count(old) != 1:
        print("ANCHOR FAIL", s.count(old), repr(old[:60])); sys.exit(1)
shutil.copy(p, p + ".bak1215j")
for old, new in pairs:
    s = s.replace(old, new, 1)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)

q = p.replace("shuttle/core.py", "shuttle_v5.py")
t = open(q, encoding="utf-8").read()
if "SHUTTLE_DIRECT_LEGS" not in t:
    old = "    kw[\"IDLE_PARK\"] = load_park()\n"
    if t.count(old) != 1:
        print("ANCHOR FAIL shuttle_v5.py"); sys.exit(1)
    new = ("    if ENV(\"SHUTTLE_DIRECT_LEGS\") is not None:   # [sungju 12/15j] e.g. \"4-6,3-6\" ; \"\" = no shortcuts\n"
           "        kw[\"DIRECT_LEGS\"] = {tuple(x.split(\"-\")) for x in ENV(\"SHUTTLE_DIRECT_LEGS\").split(\",\") if \"-\" in x}\n"
           + old)
    shutil.copy(q, q + ".bak1215j")
    open(q, "w", encoding="utf-8").write(t.replace(old, new, 1))
    print("patched OK:", q)
