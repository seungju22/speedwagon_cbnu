#!/usr/bin/env python3
# 12/16 sungju: frozen_up.sh TOUR option - Gyumin's presentation world instead of gray boxes (ASCII only)
#   TOUR=1  : v5.1f = 4 facade buildings + main gate + 957 decorations ; TOUR=16 : all 16 facades + decorations
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/16q" in s:
    print("already patched"); sys.exit(0)
old1 = "--tag v414_$TAG --skip deco_pit,deco_walk\n"
new1 = "--tag v414_$TAG --skip deco_pit,deco_walk$([ -n \"$TOUR\" ] && echo ,deco_gate)   # [sungju 12/16q] tour: gate comes with facades\n"
old2 = "    $PY $C/docs/handoff/tools/c_layers.py --file $C/map/data/layers_v50/layers_v50.json --layers bld50 --tag bld_$TAG\n"
new2 = ("    if [ -n \"$TOUR\" ]; then   # [sungju 12/16q] Gyumin presentation world (facades + decorations)\n"
        "      if [ \"$TOUR\" = 16 ]; then BL=bld51_base,r01_B,r02_B,r03_B,r04_B,r05_B,r06_B,r07_B,r08_B,r09_B,r10_B,r11_B,r12_B,r13_B,r14_B,r15_B,r16_B,gate_B\n"
        "      else BL=bld51_base,r01_B,r02_B,r03_A,r04_A,r05_A,r06_A,r07_B,r08_A,r09_A,r10_A,r11_A,r12_A,r13_A,r14_A,r15_A,r16_A,gate_B; fi\n"
        "      echo \"[2/5] tour world TOUR=$TOUR (facades + 957 decorations)\"\n"
        "      $PY $C/docs/handoff/tools/c_layers.py --file $C/map/data/layers_v51b/layers_v51b.json --layers $BL --tag bld51_$TAG\n"
        "      $PY $C/docs/handoff/tools/c_layers.py --file $C/map/data/layers_v51f/layers_v51f_extra.json --tag ext51f_$TAG\n"
        "    else\n"
        "  " + old2 +
        "    fi\n")
for o in (old1, old2):
    if s.count(o) != 1:
        print("ANCHOR FAIL", s.count(o), repr(o[:60])); sys.exit(1)
shutil.copy(p, p + ".bak1216q")
s = s.replace(old1, new1, 1).replace(old2, new2, 1)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
