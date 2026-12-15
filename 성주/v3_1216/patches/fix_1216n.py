#!/usr/bin/env python3
# 12/16 sungju: start stop from the real pose (ASCII only)
import os, sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "sungju 12/16n" in s:
    print("already patched"); sys.exit(0)
old = ('    def tick(self):\n'
       '        now = self.now()\n')
new = ('    def tick(self):\n'
       '        now = self.now()\n'
       '        if not getattr(self, "_start_key_done", False):   # [sungju 12/16n] start stop from the real pose\n'
       '            xy = self.pose_xy()\n'
       '            if xy is not None:\n'
       '                self._start_key_done = True\n'
       '                with self.lock:\n'
       '                    free = self.state == "IDLE" and not self.in_leg and not self.requests\n'
       '                if free and not os.environ.get("SHUTTLE_INITIAL_KEY"):\n'
       '                    best = min(self.R.order, key=lambda k: math.hypot(self.R.locations[k]["goal"][0] - xy[0],\n'
       '                                                                   self.R.locations[k]["goal"][1] - xy[1]))\n'
       '                    d = math.hypot(self.R.locations[best]["goal"][0] - xy[0], self.R.locations[best]["goal"][1] - xy[1])\n'
       '                    if d <= 15.0 and best != self.cur_key:\n'
       '                        with self.lock:\n'
       '                            self.cur_key = best\n'
       '                            self.seg_from = best\n'
       '                        self.info(f"start stop from position: {self.kname(best)} ({d:.1f} m)")\n')
if s.count(old) != 1:
    print("ANCHOR FAIL", s.count(old)); sys.exit(1)
if "\nimport os\n" not in s:
    s = s.replace("\nimport math\n", "\nimport math\nimport os\n", 1)
shutil.copy(p, p + ".bak1216n")
open(p, "w", encoding="utf-8").write(s.replace(old, new, 1))
print("patched OK:", p)
