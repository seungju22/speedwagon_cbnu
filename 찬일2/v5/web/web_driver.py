"""브라우저판 가짜 시뮬레이터 (Pyodide 안에서 돎). 패널의 /api/state, /api/cmd, /api/sim 을 JS 가 이 함수들로 바꿔 부름"""
import json
import threading

from shuttle.core import Params
from shuttle.sim import Sim
from shuttle.sim_cmd import make_sim_cmd

sim = Sim(Params(OPERATION="demand", DWELL_SEC=5.0), vehicle="sprinter", quiet=True, control=True)
lock = threading.RLock()
speed = {"x": 5.0}
_sim_cmd = make_sim_cmd(sim, sim.core, sim.B, lock, speed)


def state(since):
    s = sim.core.snapshot(int(since))
    s["sim"] = True
    s["sim_speed"] = speed["x"]
    return json.dumps(s, ensure_ascii=False)


def cmd(body):
    b = json.loads(body or "{}")
    try:
        ok = sim.core.command(str(b.get("cmd", "")), b.get("stop"))
    except Exception as e:
        sim.core.error(f"패널 명령 처리 오류: {e!r}")
        ok = False
    return json.dumps({"ok": bool(ok)})


def simcmd(body):
    try:
        return json.dumps(_sim_cmd(json.loads(body or "{}")) or {"ok": True}, ensure_ascii=False)
    except Exception as e:
        return json.dumps({"ok": False, "error": repr(e)})


def advance(wall_dt):
    """화면 시간 wall_dt 초만큼 (배속 곱해서) 시뮬레이션을 돌림. 한 번에 최대 3초어치"""
    n = int(min(wall_dt * speed["x"], 3.0) / sim.dt + 0.5)
    for _ in range(n):
        sim.step()
    return n
