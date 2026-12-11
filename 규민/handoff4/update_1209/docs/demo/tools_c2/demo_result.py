#!/usr/bin/env python3
# 세션107 c2: docs/demo/tools_c/demo_result.py 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션105b: docs/demo/tools 사본(바꾼 것 없음)
"""세션105 시연 묶음: 항목 하나 끝난 뒤 결과 한 줄(화면)과 json 한 줄(기록 파일에 덧붙임)
입력(회차 도구가 남긴 것만 읽음): <logs>/sum_<TAG>.json(구간 도착·걸린 s·정차 앞뒤·옆),
  <logs>/scn_<TAG>/<TAG>_eval.json(시나리오 첫 검출·최소 거리·섬·충돌·판정), <logs>/startchk_<TAG>.txt(기동 확인),
  둘러보기는 --tour <json>(s104_tour.py 결과)
사용: python3 demo_result.py --item 2 --tag <TAG> --logs <dir> [--tour f] [--out runs.jsonl] [--extra k=v ...]"""
import argparse, json, re
from pathlib import Path
ap = argparse.ArgumentParser(); ap.add_argument("--item", type=int, required=True); ap.add_argument("--tag", required=True)
ap.add_argument("--logs", required=True); ap.add_argument("--tour", default=""); ap.add_argument("--out", default=""); ap.add_argument("--extra", nargs="*", default=[])
a = ap.parse_args(); L = Path(a.logs); r = dict(item=a.item, tag=a.tag); ok = False
def rd(p):
    try: return json.loads(Path(p).read_text())
    except Exception: return None
sk = L / f"startchk_{a.tag}.txt"
if sk.exists():
    t = sk.read_text(); m = re.search(r" ok (\d)", t); r["startchk_ok"] = int(m.group(1)) if m else None
    m = re.search(r"avail_MiB (\d+)", t); r["startchk_avail"] = int(m.group(1)) if m else None
sm = rd(L / f"sum_{a.tag}.json")
if sm:
    sg = sm.get("segs", [])[-1] if sm.get("segs") else {}
    r.update(arrived=sg.get("arrived"), seg_s=sg.get("elapsed_s"), stop_along=sg.get("stop_along_m"), stop_lat=sg.get("stop_lat_m"), hits=sg.get("hits"))
if a.item == 1:
    ok = bool(r.get("arrived")) and (r.get("hits") or 0) == 0
    line = f"순환 구간 1: {'도착' if r.get('arrived') else '도착 못 함'} {r.get('seg_s')} s, 정차 앞뒤 {r.get('stop_along')} 옆 {r.get('stop_lat')} m, 충돌 {r.get('hits')}"
elif a.item in (2, 3, 4):
    ev = rd(L / f"scn_{a.tag}" / f"{a.tag}_eval.json"); e = ev[0] if ev else {}
    fd = (e.get("first_det") or {}).get("gap")
    r.update(scn=e.get("id"), first_det=fd, min_dist=e.get("min_dist"), stopped=e.get("stopped"), hold=e.get("hold"), collision=e.get("collision"), verdict=e.get("verdict"), run_status=e.get("run_status"))
    ok = bool(e) and e.get("verdict") == "통과"
    st = "섬" if e.get("stopped") or e.get("hold") else "안 섬"
    line = f"{e.get('id', '?')}: 첫 검출 {fd} m, 최소 {e.get('min_dist')} m, {st}, 충돌 {e.get('collision')}, {e.get('verdict', '결과 없음')}"
else:
    tj = rd(a.tour) if a.tour else None
    if tj: r.update(tour_wall_s=tj.get("wall_s"), fps_mean=tj.get("fps_mean"), fps_min_1s=tj.get("fps_min_1s"), stalls=tj.get("stalls_over_0_25s"))
    ok = bool(tj) and (tj.get("wall_s") or 0) > 100
    line = f"둘러보기: {r.get('tour_wall_s')} s, FPS 평균 {r.get('fps_mean')} 1 s 최저 {r.get('fps_min_1s')}" if tj else "둘러보기: 결과 없음"
for kv in a.extra:
    k, _, v = kv.partition("="); r[k] = v
r["ok"] = ok; r["line"] = line
if a.out:
    with open(a.out, "a") as f: f.write(json.dumps(r, ensure_ascii=False) + "\n")
print(("성공 " if ok else "실패 ") + line)
