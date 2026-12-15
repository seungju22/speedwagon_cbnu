#!/usr/bin/env python3
# 12/15 sungju: own velocity estimate for clustering objects (ASCII only)
import sys, shutil
p = sys.argv[1]
s = open(p, encoding="utf-8").read()
if "class VelEst" in s:
    print("already patched"); sys.exit(0)
CLS = '''
class VelEst:
    """[sungju 12/15] clustering objects come with 0 m/s and changing ids: associate by position, fit velocity"""
    def __init__(self, win_s=1.0, gate=1.5, keep_s=0.6, min_span=0.5, min_disp=0.5, min_v=0.6):
        self.tr = []
        self.win_s, self.gate, self.keep_s = win_s, gate, keep_s
        self.min_span, self.min_disp, self.min_v = min_span, min_disp, min_v

    def update(self, objs, now):
        self.tr = [t for t in self.tr if now - t["last"] < self.keep_s]
        used = set()
        for o in objs:
            best, bd = None, self.gate
            for i, t in enumerate(self.tr):
                if i in used:
                    continue
                _, lx, ly = t["h"][-1]
                d = math.hypot(o.x - lx, o.y - ly)
                if d < bd:
                    best, bd = i, d
            if best is None:
                self.tr.append({"h": [(now, o.x, o.y)], "last": now})
                used.add(len(self.tr) - 1)
                continue
            used.add(best)
            t = self.tr[best]
            t["h"].append((now, o.x, o.y))
            t["last"] = now
            t["h"] = [h for h in t["h"] if now - h[0] <= self.win_s]
            if math.hypot(o.vx, o.vy) > 0.2:
                continue
            h = t["h"]
            span = h[-1][0] - h[0][0]
            if len(h) < 4 or span < self.min_span:
                continue
            if math.hypot(h[-1][1] - h[0][1], h[-1][2] - h[0][2]) < self.min_disp:
                continue
            tm = sum(e[0] for e in h) / len(h)
            xm = sum(e[1] for e in h) / len(h)
            ym = sum(e[2] for e in h) / len(h)
            stt = sum((e[0] - tm) ** 2 for e in h)
            vx = sum((e[0] - tm) * (e[1] - xm) for e in h) / stt
            vy = sum((e[0] - tm) * (e[2] - ym) for e in h) / stt
            if math.hypot(vx, vy) >= self.min_v:
                o.vx, o.vy = vx, vy
        return objs


def run_ros():'''
if s.count("\ndef run_ros():") != 1 or s.count("            self.real_objs = out\n") != 1:
    print("ANCHOR FAIL"); sys.exit(1)
shutil.copy(p, p + ".bak1215c")
s = s.replace("\ndef run_ros():", CLS, 1)
s = s.replace("            self.real_objs = out\n",
              "            if not hasattr(self, \"vest\"):\n"
              "                self.vest = VelEst()\n"
              "                self.sup.c.setdefault(\"vel_est\", 1)\n"
              "            if self.sup.c.get(\"vel_est\", 1):\n"
              "                self.vest.update(out, time.monotonic())\n"
              "            self.real_objs = out\n", 1)
open(p, "w", encoding="utf-8").write(s)
print("patched OK:", p)
