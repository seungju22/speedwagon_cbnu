#!/usr/bin/env python3
# 12/16 sungju: route table update from test drive (needs fix_1216l.py) (ASCII only)
import re, sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/16m" in s:
    print("already patched"); sys.exit(0)
if "sungju 12/16l" not in s:
    print("apply fix_1216l.py first"); sys.exit(1)
ON = ('{"3-1": ["4"], "3-2": ["4"], "3-5": ["4"], "3-6": ["4"], "6-2": ["1"], '
      '"1-4": ["2"], "6-4": ["3"], "5-4": ["3"], "2-6": ["4"], "2-5": ["4"], "2-1": ["4"]}')
XY = '{"3-1": [(512.7, 770.06, 51.3)], "4-1": [(512.7, 770.06, 51.3)], "2-1": [(512.7, 770.06, 51.3)]}'
s2, n1 = re.subn(r"^    DIRECT_ON = .*$", '    DIRECT_ON = ' + ON + '  # [sungju 12/16m] stops kept as vias on shortest legs', s, count=1, flags=re.M)
s2, n2 = re.subn(r"^    DIRECT_XY = .*$", '    DIRECT_XY = ' + XY + '  # [sungju 12/16m] extra via points (road 1333, not parking road 1200)', s2, count=1, flags=re.M)
if n1 != 1 or n2 != 1:
    print("ANCHOR FAIL", n1, n2); sys.exit(1)
shutil.copy(p, p + ".bak1216m")
open(p, "w", encoding="utf-8").write(s2)
print("patched OK:", p)
