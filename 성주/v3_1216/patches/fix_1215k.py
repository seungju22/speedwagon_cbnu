#!/usr/bin/env python3
# 12/15 sungju: every leg uses the shortest route (needs fix_1215j.py first) (ASCII only)
import re, sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/15k" in s:
    print("already patched"); sys.exit(0)
if "sungju 12/15j" not in s:
    print("apply fix_1215j.py first"); sys.exit(1)
ON = ('{"3-1": ["4"], "3-2": ["4"], "3-5": ["4"], "3-6": ["4"], "6-2": ["1"]}')
s2, n1 = re.subn(r"^    DIRECT_LEGS = .*$",
                 '    DIRECT_LEGS = "none"  # [sungju 12/15k] "all" = shortest route every leg (run_v5.sh sets it), or set of (from,to)\n'
                 '    DIRECT_ON = ' + ON + '  # stops lying on the shortest path (route_dryrun.py, v3.3zb)',
                 s, count=1, flags=re.M)
old = ('        if (frm, target) in getattr(self.P, "DIRECT_LEGS", set()):\n'
       '            return []          # [sungju 12/15j] shortcut: goal only, Autoware shortest route\n')
new = ('        dl = getattr(self.P, "DIRECT_LEGS", "none")   # [sungju 12/15k]\n'
       '        if dl == "all":\n'
       '            return list(self.P.DIRECT_ON.get(f"{frm}-{target}", []))\n'
       '        if dl != "none" and (frm, target) in dl:\n'
       '            return []          # [sungju 12/15j] shortcut: goal only, Autoware shortest route\n')
n2 = s2.count(old)
if n1 != 1 or n2 != 1:
    print("ANCHOR FAIL", n1, n2); sys.exit(1)
shutil.copy(p, p + ".bak1215k")
open(p, "w", encoding="utf-8").write(s2.replace(old, new, 1))
print("patched OK:", p)

q = p.replace("shuttle/core.py", "shuttle_v5.py")
t = open(q, encoding="utf-8").read()
old = '        kw["DIRECT_LEGS"] = {tuple(x.split("-")) for x in ENV("SHUTTLE_DIRECT_LEGS").split(",") if "-" in x}\n'
new = ('        dv = ENV("SHUTTLE_DIRECT_LEGS").strip()   # [sungju 12/15k] all / none / "4-6,3-6"\n'
       '        kw["DIRECT_LEGS"] = dv if dv in ("all", "none") else {tuple(x.split("-")) for x in dv.split(",") if "-" in x}\n')
if t.count(old) == 1:
    shutil.copy(q, q + ".bak1215k")
    t = t.replace(old, new, 1)
    open(q, "w", encoding="utf-8").write(t)
    print("patched OK:", q)
r = p.replace("shuttle/core.py", "run_v5.sh")
u = open(r, encoding="utf-8").read()
if "export SHUTTLE_DIRECT_LEGS" not in u:
    exp = 'export SHUTTLE_DIRECT_LEGS=${SHUTTLE_DIRECT_LEGS-all}   # [sungju 12/15k]\n'
    if u.count('PASS="SHUTTLE_DIRECT_LEGS ') == 1:
        u = u.replace('PASS="SHUTTLE_DIRECT_LEGS ', exp + 'PASS="SHUTTLE_DIRECT_LEGS ', 1)
    elif u.count('PASS="SHUTTLE_UI_HOST ') == 1:
        u = u.replace('PASS="SHUTTLE_UI_HOST ', exp + 'PASS="SHUTTLE_DIRECT_LEGS SHUTTLE_UI_HOST ', 1)
    else:
        print("ANCHOR FAIL run_v5.sh"); sys.exit(1)
    shutil.copy(r, r + ".bak1215k")
    open(r, "w", encoding="utf-8").write(u)
    print("patched OK:", r)
