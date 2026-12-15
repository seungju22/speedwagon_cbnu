# 11/24 C1: scn_batch_s93b.py 사본. 실행기 scn_run_s97.py(late_ok·hold_after_trigger·--no-next-lap), 환경 변수 SCN_NO_NEXT_LAP=1 이면 --no-next-lap 넘김
# 11/18: scn_batch.py 사본. 실행기만 scn_run_s93b.py 로(셔틀 정지 중 1 m 앞 기다림, 차 다리 노선 좌표)
"""11/16: 인지 시나리오 묶음 실행(한 부팅·한 회차에 여러 개). 11/17 용.

하는 일
1. 순서 짜기: 시나리오 자리를 순환 노선 한 줄 좌표(구간 길이 누적)로 바꾸고, 자차 출발 자리부터 노선 순서대로 늘어놓음.
   한 시나리오가 차지하는 길 = [자리 - approach - 5, 자리 + 물체 최대 ds + end_after + 10]. 앞 것과 겹치면 다음 바퀴로 미룸
2. 회차 구간 파일: 바퀴 수만큼 기본 구간 파일(LOOP_SEGS)을 이어 붙인 새 파일(이름 끝 _L<바퀴>)을 씀 -> 회차 스크립트가 그대로 읽음
3. 실행: scn_run.py 를 한 번 띄워 순서대로(B2@2 꼴 바퀴 표시) 돌림. 실행기 자체가 죽으면 끝난 것을 빼고 남은 것으로 다시 띄움(최대 3번)
   시나리오 하나가 실패해도(spawn 실패·오류) 실행기 안에서 지우고 다음으로 감
4. 끝나면 --objlog 가 있으면 scn_eval.py 로 표(json)와 한 줄 결과를 냄
사용
  python scn_batch.py --plan plans/s93_p1.txt --out <dir> --tag s93p1 [--speed 15] [--start-seg 1 --start-s 0] \
      [--segs-base integration/config/s90d_seg_L.txt --segs-out <file>] [--objlog <csv>] [--plan-only]"""
import argparse, json, os, signal, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from scn_geom import Route

ap = argparse.ArgumentParser(); ap.add_argument("--defs", default=os.path.join(HERE, "scenarios_v1.json"))
ap.add_argument("--plan"); ap.add_argument("--ids", default=""); ap.add_argument("--out", default=os.path.join(HERE, "out")); ap.add_argument("--tag", default="batch")
ap.add_argument("--speed", type=int, default=15); ap.add_argument("--start-seg", type=int, default=1); ap.add_argument("--start-s", type=float, default=0.0)
ap.add_argument("--max-laps", type=int, default=3); ap.add_argument("--lap-s", type=float, default=986.0, help="한 바퀴 시간 어림(s90d 4b 986 s)")
ap.add_argument("--segs-base"); ap.add_argument("--segs-out"); ap.add_argument("--objlog"); ap.add_argument("--plan-only", action="store_true")
ap.add_argument("--python", default=sys.executable)
a = ap.parse_args()
D = json.load(open(a.defs)); DF = D["defaults"]; SC = {s["id"]: s for s in D["scenarios"]}
R = Route(os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(a.defs)), D["map"]["route_cache"])))
OFF = {}; acc = 0.0
for k in sorted(R.S): OFF[k] = acc; acc += R.length(k)
LT = acc
ids = [l.split("#")[0].strip() for l in open(a.plan)] if a.plan else a.ids.split(",")
ids = [i for i in ids if i]


def extent(sc):
    st = sc["site"]; g = OFF[st["seg"]] + st["s"]; ob = sc.get("objects", [])
    dmin = min([o["at"][0] for o in ob] + [0]); dmax = max([o["at"][0] for o in ob] + [lg["to"][0] for o in ob for lg in o.get("legs", []) if "to" in lg] + [0])
    return g + dmin - sc.get("approach_m", DF["approach_m"]) - 5, g + dmax + DF["end_after_pass_m"] + 10


g0 = OFF[a.start_seg] + a.start_s
runnable, passive = [], []
for i in ids:
    sc = SC[i]
    if sc.get("objects") or sc.get("reuse"):
        base = SC[sc["reuse"][0]] if sc.get("reuse") and not sc.get("objects") else sc
        e0, e1 = extent(base); r0 = (e0 - g0) % LT
        rs = (OFF[base["site"]["seg"]] + base["site"]["s"] - g0) % LT
        if rs < base.get("approach_m", DF["approach_m"]) + 5: r0 = 0.0     # 출발 자리 바로 앞(B1 정문 횡단보도): 맨 앞에. 실행기는 approach_m 을 줄인 정의를 씀
        runnable.append((i, r0, r0 + (e1 - e0)))
    else:
        passive.append(i)
runnable.sort(key=lambda x: x[1]); order = []; left = runnable; lap = 1
while left and lap <= a.max_laps:
    cur = -1e9; nxt = []
    for i, r0, r1 in left:
        if r0 >= cur: order.append((i, lap)); cur = r1
        else: nxt.append((i, r0, r1))
    left = nxt; lap += 1
laps = max([l for _, l in order] + [1])
os.makedirs(a.out, exist_ok=True)
summary = dict(plan=ids, order=["%s@%d" % x for x in order], dropped=[x[0] for x in left], passive=passive, laps=laps,
               est_s=round(laps * a.lap_s + sum(SC[i].get("hold_s", DF["hold_s"]) for i, _ in order)))
json.dump(summary, open(os.path.join(a.out, "%s_plan.json" % a.tag), "w"), ensure_ascii=False, indent=1)
print("order", " ".join(summary["order"])); print("laps", laps, "est_s", summary["est_s"], "passive", ",".join(passive), "dropped", ",".join(summary["dropped"]))
if a.segs_base and a.segs_out:
    base = [l for l in open(a.segs_base) if l.strip() and not l.startswith("#")]
    with open(a.segs_out, "w") as f:
        f.write("# 11/16 scn_batch.py: %s 를 %d 바퀴로(이름 끝 _L<바퀴>). 계획 %s\n" % (a.segs_base, laps, a.tag))
        for lp in range(1, laps + 1):
            for l in base: c = l.split(" ", 1); f.write("%s_L%d %s" % (c[0], lp, c[1]))
    print("segs", a.segs_out)
if a.plan_only: sys.exit(0)

proc = [None]
def fwd(sig, _):
    if proc[0] and proc[0].poll() is None: proc[0].send_signal(sig)
    sys.exit(1)
signal.signal(signal.SIGINT, fwd); signal.signal(signal.SIGTERM, fwd)
jl = os.path.join(a.out, "%s_runs.jsonl" % a.tag); todo = ["%s@%d" % x for x in order]
for attempt in range(1, 4):
    if not todo: break
    cmd = [a.python, os.path.join(HERE, "scn_run_s97.py"), "--defs", a.defs, "--ids", ",".join(todo), "--speed", str(a.speed), "--out", a.out, "--tag", a.tag,
           "--max-wall", str(int(summary["est_s"] * 1.6) + 600)]
    if os.environ.get("SCN_NO_NEXT_LAP") == "1": cmd.append("--no-next-lap")
    print("run", attempt, " ".join(cmd[2:6]), flush=True); proc[0] = subprocess.Popen(cmd); rc = proc[0].wait()
    done = set()
    if os.path.exists(jl):
        for l in open(jl):
            r = json.loads(l)
            if r.get("ev") in ("end", "skip"): done.add(r.get("id"))
    todo = [t for t in todo if t.split("@")[0] not in done and not any(d.startswith(t.split("@")[0] + "-") for d in done)]
    print("runner rc", rc, "left", todo, flush=True)
    if rc == 0: break
if a.objlog and os.path.exists(a.objlog):
    subprocess.call([sys.executable, os.path.join(HERE, "scn_eval.py"), jl, a.objlog, "--defs", a.defs, "--out", os.path.join(a.out, "%s_eval.json" % a.tag)])
