#!/usr/bin/env python3
"""세션105 0단계: 시연용 둘러보기 전용 레이어 판 v5.1d (2026-12-04 사용자 결정 3)
- 104 둘러보기 길(integration/docs/tools/s104_tour.py 의 길 점)에서 가까운 외벽 동만 B(외벽 패널), 나머지는 A(v5.0 회색 상자)
- 새 actor 파일은 안 만듦. v5.1b actor 파일(map/data/layers_v51b/layers_v51b.json)을 바이트 그대로 쓰고 층 고름만 새로 적음
- 출력 map/data/layers_v51d/: steps_v51d.csv(setup_world 가 읽는 꼴, 단계 0 = v5.0, 단계 1.. = v5.1d 와 빼는 차례), v51d_changes.json, check_v51d.json
- 보이는 동 잣대: 동 패널 actor 중 길 선분까지 가장 가까운 거리 <= --near m(기본 50). 길에서 먼 동부터 빼는 차례도 이 거리로 정함
사용: python3 map/scripts/s105_make_v51d.py [--near 50]"""
import argparse, collections, csv, hashlib, json, math
from pathlib import Path
C = Path.home() / "campus_mobility_sim"
ap = argparse.ArgumentParser(); ap.add_argument("--near", type=float, default=50.0); a = ap.parse_args()
SRC = C / "map/data/layers_v51b/layers_v51b.json"; STEPS_B = C / "map/data/layers_v51b/steps_v51b.csv"; TOUR = C / "integration/docs/tools/s104_tour.py"
OUT = C / "map/data/layers_v51d"; OUT.mkdir(parents=True, exist_ok=False)
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
# 104 둘러보기 길 점(s104_tour.py KEY 의 x,y 차례, 겹치는 점 하나로)
R = [(297, 943), (275, 962), (325, 924), (348, 907), (378, 884), (443, 844), (504, 799), (525, 781), (563, 755), (644, 689)]
def dseg(p, s, e):
    (ax, ay), (bx, by), (px, py) = s, e, p; dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy))); return math.hypot(px - ax - t * dx, py - ay - t * dy)
acts = json.loads(SRC.read_text())["actors"]; cnt = collections.Counter(x["layer"] for x in acts)
pts = collections.defaultdict(list); name = {}
for x in acts:
    if x["layer"].endswith("_B"): pts[x["layer"][:-2]].append((x["x"], x["y"]))
# 동 이름(v5.1b 단계표 add_building)
name["r01"] = "N13 경영대학 본관 (N13)"; name["r02"] = "N2 법학전문대학원 (N2) (8 m 패널)"; name["gate"] = "정문 gate_B"
for k in range(3, 17): name[f"r{k:02d}"] = [r for r in csv.DictReader(open(STEPS_B)) if r["step"] == str(k)][0]["add_building"]
near = {g: round(min(min(dseg(p, R[i], R[i + 1]) for i in range(len(R) - 1)) for p in ps), 1) for g, ps in pts.items()}
keep = sorted([g for g in near if near[g] <= a.near], key=lambda g: near[g])
def layers(sel):
    L = ["bld51_base"] + [f"r{k:02d}_{'B' if f'r{k:02d}' in sel else 'A'}" for k in range(1, 17)] + (["gate_B"] if "gate" in sel else [])
    return L, sum(cnt[x] for x in L)
rows = [dict(step=0, name="v5.0(0동)", drop="-", load_file="map/data/layers_v50/layers_v50.json", load_layers="bld50", skip_v414="deco_pit,deco_walk", B_groups="-", B_panels=0, bld_actors=5176)]
sel = list(keep); i = 1
while True:
    L, n = layers(sel)
    rows.append(dict(step=i, name="v5.1d" if i == 1 else f"v5.1d-{i - 1}", drop="-" if i == 1 else dropped, load_file="map/data/layers_v51b/layers_v51b.json",
                     load_layers=",".join(L), skip_v414="deco_pit,deco_walk,deco_gate" if "gate" in sel else "deco_pit,deco_walk",
                     B_groups=" ".join(sel), B_panels=sum(cnt[f"{g}_B"] for g in sel), bld_actors=n))
    if not sel: break
    dropped = max(sel, key=lambda g: near[g]); sel = [g for g in sel if g != dropped]; i += 1
with open(OUT / "steps_v51d.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
chk = dict(near_m=a.near, route=R, dist_to_route_m={g: dict(name=name.get(g, g), dist=near[g], B_panels=cnt[f"{g}_B"], A_boxes=cnt.get(f"{g}_A", 0)) for g in sorted(near, key=lambda g: near[g])},
           every_group_once=all(sum(1 for x in rows[1]["load_layers"].split(",") if x.startswith(f"r{k:02d}_")) == 1 for k in range(1, 17)),
           missing_layers=[x for r in rows[1:] for x in r["load_layers"].split(",") if x not in cnt])
(OUT / "check_v51d.json").write_text(json.dumps(chk, ensure_ascii=False, indent=1))
ch = dict(version="레이어 v5.1d(둘러보기 전용)", session="s105", date="2026-12-04", decision="사용자 결정 3(세션104 판단 7): 둘러보기 길에서 보이는 외벽 동만 남기고 나머지 v5.0 회색. 목표 FPS 평균 15 이상·1 s 최저 10 이상, 못 넘으면 길에서 먼 외벽부터 하나씩 뺌",
          base=dict(layers_v51b_json=sha(SRC), steps_v51b_csv=sha(STEPS_B), s104_tour_py=sha(TOUR)), rule=f"길 선분까지 패널 최소 거리 <= {a.near} m 를 '보이는 동'으로 봄(판단, 보수)",
          kept=[dict(group=g, name=name.get(g, g), dist_m=near[g], B_panels=cnt[f"{g}_B"]) for g in keep],
          set_to_A=[dict(group=g, name=name.get(g, g), dist_m=near[g]) for g in sorted(near, key=lambda g: near[g]) if g not in keep],
          drop_order=[r["drop"] for r in rows[2:]], new_actor_file="없음(v5.1b actor 파일 층 고름만)", script=sha(Path(__file__)))
(OUT / "v51d_changes.json").write_text(json.dumps(ch, ensure_ascii=False, indent=1))
for r in rows: print(r["step"], r["name"], r["drop"], r["B_groups"], r["B_panels"], r["bld_actors"])
print("check", chk["every_group_once"], chk["missing_layers"])
