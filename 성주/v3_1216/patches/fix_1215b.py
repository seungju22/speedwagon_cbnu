#!/usr/bin/env python3
# 12/15 sungju: judgement core.py - keep "still" time when clustering re-IDs a still object (ASCII only)
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/15 re-ID" in s:
    print("already patched"); sys.exit(0)
old = '                rec = self.obj_still[key] = {"still": 0.0, "seen": now}\n'
if s.count(old) != 1:
    print("ANCHOR FAIL", s.count(old)); sys.exit(1)
new = ('                inh = 0.0   # [sungju 12/15 re-ID] clustering gives a still object a new id -> inherit still time\n'
       '                for r0 in self.obj_still.values():\n'
       '                    if "x" in r0 and math.hypot(r0["x"] - o["x"], r0["y"] - o["y"]) < 1.5:\n'
       '                        inh = max(inh, r0["still"])\n'
       '                rec = self.obj_still[key] = {"still": inh, "seen": now}\n'
       '            rec["x"], rec["y"] = o["x"], o["y"]\n')
shutil.copy(p, p + ".bak1215")
s = s.replace(old, new)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
