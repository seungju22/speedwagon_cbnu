#!/usr/bin/env python3
# 12/15 sungju: contact latch for safety_supervisor.py (ASCII only)
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "self.contact_latch" in s:
    print("already patched"); sys.exit(0)
shutil.copy(p, p + ".bak1215")

def rep(old, new, n=1):
    global s
    k = s.count(old)
    if k != n:
        print("ANCHOR FAIL", k, repr(old[:70])); sys.exit(1)
    s = s.replace(old, new)

rep("            self.hold = False          #",
    "            self.contact_latch = None          # [sungju 12/15] contact suspected -> stop until operator 'clear'\n"
    "            self.hold_gap = 1e9\n"
    "            self.hold = False          #")
rep("            pub_kmh = None\n",
    "            if self.contact_latch and self.enabled:\n"
    "                cap_kmh = 0.0\n"
    "            pub_kmh = None\n")
rep("                if self.enabled and d.tier >= 2 and d.gap <= c[\"standoff\"] + 1.5",
    "                was_hold = self.hold\n"
    "                if self.enabled and d.tier >= 2 and d.gap <= c[\"standoff\"] + 1.5")
rep("                    self.hold = True\n",
    "                    self.hold = True\n"
    "                    self.hold_gap = d.gap\n")
rep("                want_estop = (self.enabled and ((d.hard and self.ego[3] > 0.3) or self.hold)) or jh_gate",
    "                if self.hold:\n"
    "                    self.hold_gap = min(self.hold_gap, d.gap)\n"
    "                # [sungju 12/15] contact latch: hit while moving, or object vanished right at the bumper\n"
    "                if self.enabled and self.contact_latch is None:\n"
    "                    if (d.tier == 3 or self.hold) and d.gap <= c.get(\"contact_gap\", 0.5) and self.ego[3] > 0.5:\n"
    "                        self.contact_latch = f\"hit {d.obj} gap={d.gap:.1f}m v={self.ego[3] * 3.6:.1f}km/h\"\n"
    "                    elif was_hold and not self.hold and self.hold_gap <= c.get(\"vanish_gap\", 1.0):\n"
    "                        self.contact_latch = f\"vanished at bumper ({self.hold_gap:.1f}m)\"\n"
    "                    if self.contact_latch:\n"
    "                        self.event(\"LATCH\", \"ON contact suspected: \" + self.contact_latch + \" -> check, then cmd 'clear'\")\n"
    "                want_estop = (self.enabled and ((d.hard and self.ego[3] > 0.3) or self.hold or bool(self.contact_latch))) or jh_gate")
rep("                elif a[0] == \"params\":",
    "                elif a[0] == \"clear\":\n"
    "                    self.event(\"LATCH\", f\"OFF by operator (was: {self.contact_latch})\")\n"
    "                    self.contact_latch = None\n"
    "                elif a[0] == \"params\":")
rep("            m.data = json.dumps(safety_state(self.sup.last, self.hold, self.jhold, self.enabled), ensure_ascii=False)",
    "            st = safety_state(self.sup.last, self.hold, self.jhold, self.enabled)\n"
    "            if self.contact_latch and self.enabled:\n"
    "                st = {\"state\": \"HOLD\", \"reason\": \"CONTACT? operator check: \" + self.contact_latch}\n"
    "            m.data = json.dumps(st, ensure_ascii=False)")
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
