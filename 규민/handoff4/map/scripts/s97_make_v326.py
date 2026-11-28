#!/usr/bin/env python3
"""세션97 A1a: 도로망 v3.26 = v3.25(2c47e79c) + 고침 목록(map/data/s97_v326_spec.json). s96c_make_v325.py 사본, hold_end 더함
  hold_end: true 면 [a0, a1] 에서 0 -> X 로 켜고 road 끝까지 X 유지(b0, b1 안 씀). road 끝이 교차로이고 그 교차로 연결 road 에 인도가 없을 때만 씀
고침 종류 shift(세션91c 1b 와 같은 생각): 한 road 의 driving 차선(drv_lane) 폭을 X 늘리고 바로 바깥 sidewalk 차선(sw_lane) 폭을 X 줄임.
  두 폭 합(= 도로 전체 폭, OSM 도로 면으로 본 바깥 끝) 그대로 -> 턱 선만 바깥으로 옮김. 레인렛은 안 건드림
  X 는 s 구간 [a0, a1] 에서 3차(smoothstep)로 0 -> X, [a1, b0] X, [b0, b1] 에서 X -> 0. 0 <= a0, b1 <= road 길이(양 끝 폭 그대로라 이웃 road 와 이음 그대로)
  받는 꼴: laneSection 하나, 두 차선 폭 기록이 상수 하나(이번 세 road 모두 그럼, assert)
사용: .venv-carla/bin/python map/scripts/s97_make_v326.py <src.xodr> <out.xodr> <changes.json> <spec.json>"""
import hashlib, json, re, sys
from pathlib import Path
SRC, OUT, OC, SPF = [Path(a) for a in sys.argv[1:5]]
SP = json.loads(SPF.read_text()); t = SRC.read_text(); src_sha = hashlib.sha256(t.encode()).hexdigest(); log = []
def wline(s, a, b, c, d): return f'<width sOffset="{s:.6f}" a="{a:.9f}" b="{b:.9f}" c="{c:.9f}" d="{d:.9f}"/>'
SW_MIN = 1.2
for sp in SP["shift"]:
    rid, dl, sl, X = sp["road"], sp["drv_lane"], sp["sw_lane"], sp["X"]; a0, a1, b0, b1 = sp["s"]
    m = re.search(r'(?ms)^ *<road name="[^"]*" length="([\d.]+)" id="%d" junction="(-?\d+)">\n.*?^ *</road>\n' % rid, t); assert m, rid
    b = m.group(0); L = float(m.group(1)); assert (0 <= a0 < a1 <= L) if sp.get("hold_end") else (0 <= a0 < a1 <= b0 < b1 <= L), (rid, L, sp["s"])
    assert len(re.findall(r'<laneSection ', b)) == 1, "laneSection 하나만 받음"
    def recs(lane):
        lm = re.search(r'(?s)<lane id="%d" type="(\w+)" level="\w+">.*?</lane>' % lane, b); assert lm, (rid, lane)
        ws = re.findall(r'<width sOffset="([\d.e-]+)" a="([-\d.e]+)" b="([-\d.e]+)" c="([-\d.e]+)" d="([-\d.e]+)"/>', lm.group(0))
        assert len(ws) == 1 and all(float(v) == 0 for v in ws[0][2:]) and float(ws[0][0]) == 0, ("상수 폭 하나만 받음", rid, lane, ws)
        return lm, lm.group(1), float(ws[0][1])
    lmd, td, wd = recs(dl); lms, ts, ws_ = recs(sl); assert td == "driving" and ts == "sidewalk", (td, ts)
    assert ws_ - X >= SW_MIN, ("인도 최소 폭", rid, ws_ - X)
    hold = sp.get("hold_end", False); ri, ro = a1 - a0, b1 - b0
    delta = [(0.0, 0, 0, 0, 0)] if a0 > 0 else []
    if hold: delta += [(a0, 0, 0, 3 * X / ri ** 2, -2 * X / ri ** 3), (a1, X, 0, 0, 0)]
    else:
        delta += [(a0, 0, 0, 3 * X / ri ** 2, -2 * X / ri ** 3), (a1, X, 0, 0, 0), (b0, X, 0, -3 * X / ro ** 2, 2 * X / ro ** 3)]
        if b1 < L: delta.append((b1, 0, 0, 0, 0))
        if a1 == b0: delta = [r for r in delta if not (r[0] == a1 and r[1] == X and r[2:] == (0, 0, 0))]
    nd = [(s, wd + a, b_, c, d) for s, a, b_, c, d in delta]; ns = [(s, ws_ - a, -b_, -c, -d) for s, a, b_, c, d in delta]
    def put(bb, lm, rr):
        lane = lm.group(0); ind = re.search(r'\n( *)<width', lane).group(1)
        blk = re.search(r'<width [^>]*/>', lane); new = lane[:blk.start()] + ("\n" + ind).join(wline(*r) for r in rr) + lane[blk.end():]
        return bb.replace(lane, new, 1)
    nb = put(b, lmd, nd); b = nb; lms2 = re.search(r'(?s)<lane id="%d" type="sidewalk" level="\w+">.*?</lane>' % sl, nb); nb = put(nb, lms2, ns)
    def wat(rr, s):
        r = [x for x in rr if x[0] <= s + 1e-9][-1]; d = s - r[0]; return r[1] + r[2] * d + r[3] * d * d + r[4] * d ** 3
    chk = [round(wat(nd, s) + wat(ns, s), 6) for s in [i * L / 200 for i in range(201)]]; assert max(chk) - min(chk) < 1e-6 and abs(chk[0] - wd - ws_) < 1e-6
    assert abs(wat(nd, 0) - wd) < 1e-6 and abs(wat(nd, L) - wd) < 1e-6 if (a0 > 0 and b1 < L and not hold) else True
    if hold: assert abs(wat(nd, 0) - wd) < 1e-6 and abs(wat(nd, L) - wd - X) < 1e-6
    t = t[:m.start()] + nb + t[m.end():]
    log.append(dict(op="shift", road=rid, junction=m.group(2), length=L, drv_lane=dl, sw_lane=sl, X=X, s=sp["s"], why=sp["why"], old=dict(drv=wd, sw=ws_),
                    hold_end=hold, new=dict(drv=nd, sw=ns), sw_min_after=round(ws_ - X, 3), width_sum_const=True))
OUT.parent.mkdir(parents=True, exist_ok=True); OUT.write_text(t); sha = hashlib.sha256(t.encode()).hexdigest()
json.dump(dict(src=str(SRC), src_sha256=src_sha, out=str(OUT), out_sha256=sha, out_bytes=len(t.encode()), spec=str(SPF), spec_sha256=hashlib.sha256(SPF.read_bytes()).hexdigest(),
               changes=log, script="map/scripts/s97_make_v326.py", session="s97"), open(OC, "w"), ensure_ascii=False, indent=1)
print(sha[:16], len(t.encode()), [(l["road"], l["X"], l["sw_min_after"]) for l in log])
