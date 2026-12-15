#!/usr/bin/env python3
# 12/15 sungju: yield to a person entering / walking toward the lane: gentle stop ped_stand (6 m) before (ASCII only)
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/15g" in s:
    print("already patched"); sys.exit(0)
old = ('                    if worst[0] < 1 or (worst[0] == 1 and pcap < worst[1]):\n'
       '                        worst = (1, pcap, float("inf"), g0, o.id)\n')
new = ('                    if worst[0] < 1 or (worst[0] == 1 and pcap < worst[1]):\n'
       '                        worst = (1, pcap, float("inf"), g0, o.id)\n'
       '                    # [sungju 12/15g] person inside the lane, or walking toward it: plan a gentle stop ped_stand before\n'
       '                    vlat = -o.vx * math.sin(hd) + o.vy * math.cos(hd)\n'
       '                    toward = lo * vlat < 0 and abs(vlat) > 0.3\n'
       '                    if o.src == "real" and (abs(lo) - ext_lat <= hw or (toward and abs(lo) - ext_lat <= c.get("ped_near", 3.0))):\n'
       '                        ps = c.get("ped_stand", 6.0)\n'
       '                        scap = min(pcap, math.sqrt(2.0 * c.get("ped_a", 0.8) * max(g0 - ps, 0.0)))\n'
       '                        geff = g0 - (ps - c["standoff"])\n'
       '                        if worst[0] < 2 or (worst[0] == 2 and scap < worst[1]):\n'
       '                            worst = (2, scap, float("inf"), geff, o.id)\n')
if s.count(old) != 1:
    print("ANCHOR FAIL", s.count(old)); sys.exit(1)
shutil.copy(p, p + ".bak1215g")
s = s.replace(old, new, 1)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
