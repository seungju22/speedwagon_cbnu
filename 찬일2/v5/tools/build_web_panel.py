#!/usr/bin/env python3
"""버튼 패널 + 가짜 시뮬레이터를 브라우저 하나로 도는 페이지로 묶음 (Pyodide). CARLA·파이썬 설치 없이 링크로 열어 봄.

    python3 tools/build_web_panel.py [출력 폴더, 기본 web/dist]
결과: index.html (패널, fetch('/api/..') 를 브라우저 안 파이썬으로 돌림) + bundle.json (판단·안전 감시 코드와 노선 json)
"""
import json
import os
import sys

V5 = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(V5, "web", "dist")
FILES = ["shuttle/__init__.py", "shuttle/core.py", "shuttle/sim.py", "shuttle/backend_mock.py", "shuttle/stops.py",
         "shuttle/control_loop.py", "shuttle/sim_cmd.py", "control/safety_supervisor.py", "web/web_driver.py"]
PYODIDE = "https://cdn.jsdelivr.net/pyodide/v0.26.4/full/"

BOOT = r"""
<div id="pyload" style="position:fixed;inset:0;z-index:99;display:flex;align-items:center;justify-content:center;background:rgba(10,12,15,.92);color:#e8ebee;font:16px/1.5 system-ui,sans-serif;text-align:center;padding:24px">
  <div><div style="font-size:20px;font-weight:700;margin-bottom:6px">가짜 시뮬레이터 불러오는 중</div>
  <div id="pyloadmsg">브라우저 안에 파이썬을 올립니다 (처음 한 번 약 10 MB, 10~30초)</div></div></div>
<script src="__PYODIDE__pyodide.js"></script>
<script>
{
  const msg = t => { const e = document.getElementById("pyloadmsg"); if (e) e.textContent = t; };
  let W = null;
  const ready = (async () => {
    const py = await loadPyodide({ indexURL: "__PYODIDE__" });
    msg("판단·안전 감시 코드 올리는 중...");
    const r = await fetch("bundle.json");
    const files = await r.json();
    const root = "/home/pyodide/v5/";
    for (const [p, text] of Object.entries(files)) {
      const parts = (root + p).split("/").slice(0, -1);
      let d = "";
      for (const seg of parts) { if (!seg) continue; d += "/" + seg; try { py.FS.mkdir(d); } catch (e) {} }
      py.FS.writeFile(root + p, text);
    }
    py.runPython("import sys; sys.path.insert(0, '/home/pyodide/v5'); sys.path.insert(0, '/home/pyodide/v5/web')");
    W = py.pyimport("web_driver");
    let last = performance.now();
    setInterval(() => { const now = performance.now(); try { W.advance((now - last) / 1000); } catch (e) { console.error(e); } last = now; }, 100);
    document.getElementById("pyload").remove();
  })().catch(e => { msg("불러오기 실패: " + e); throw e; });
  const realFetch = window.fetch.bind(window);
  const reply = (text, status) => new Response(text, { status: status || 200, headers: { "Content-Type": "application/json" } });
  window.fetch = async (url, opt) => {
    const u = typeof url === "string" ? url : url.url;
    if (!u.startsWith("/api/")) return realFetch(url, opt);
    await ready;
    if (u.startsWith("/api/state")) return reply(W.state(+(new URL(u, location.href).searchParams.get("since") || 0)));
    const body = (opt && opt.body) || "{}";
    if (u.startsWith("/api/cmd")) { const t = W.cmd(body); return reply(t, JSON.parse(t).ok ? 200 : 400); }
    if (u.startsWith("/api/sim")) return reply(W.simcmd(body));
    return reply('{"ok":false}', 404);
  };
}
</script>
"""


def main():
    os.makedirs(OUT, exist_ok=True)
    bundle = {}
    for f in FILES:
        bundle[f] = open(os.path.join(V5, f), encoding="utf-8").read()
    for root, _, names in os.walk(os.path.join(V5, "config")):
        for n in names:
            if n.endswith((".json", ".yaml")):
                p = os.path.join(root, n)
                bundle[os.path.relpath(p, V5)] = open(p, encoding="utf-8").read()
    with open(os.path.join(OUT, "bundle.json"), "w", encoding="utf-8") as f:
        json.dump(bundle, f, ensure_ascii=False)
    html = open(os.path.join(V5, "shuttle_panel.html"), encoding="utf-8").read()
    html = html.replace("</title>", "</title>\n<meta name=\"claude:search\" content=\"충북대 캠퍼스 자율주행 셔틀의 버튼 패널과 가짜 시뮬레이터. 정류장 호출, 차 안 도착지·문·하차벨·비상정지 버튼을 누르고, 노선도에서 셔틀이 움직이는 것을 봄. 고장과 장애물을 넣어 판단과 안전 감시가 어떻게 반응하는지 시험하는 어두운 계기판 모양 화면.\">", 1)
    i = html.index("<script>")                  # 패널 스크립트보다 먼저 fetch 를 바꿔 끼움
    html = html[:i] + BOOT.replace("__PYODIDE__", PYODIDE) + html[i:]
    with open(os.path.join(OUT, "index.html"), "w", encoding="utf-8") as f:
        f.write(html)
    print("만듦:", OUT, f"(파일 {len(bundle)}개)")


if __name__ == "__main__":
    main()
