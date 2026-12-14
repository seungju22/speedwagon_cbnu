"""버튼 패널 웹 서버 (loop8_carla 와 같음). core 의 snapshot() / command() 만 쓴다.
ROS 노드에서도, 가짜 시뮬레이터에서도 같은 패널이 뜬다."""
import json
import os
import threading
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler

HTML = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "shuttle_panel.html")


def start_panel_server(core, host="127.0.0.1", port=8765, extra=None):
    """extra: {"/api/xxx": fn(body)->dict} 가짜 시뮬레이터용 추가 명령 (고장 넣기 등)"""
    extra = extra or {}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype):
            data = body if isinstance(body, bytes) else body.encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            path, _, qs = self.path.partition('?')
            if path in ('/', '/index.html'):
                try:
                    with open(HTML, 'rb') as f:
                        self._send(200, f.read(), 'text/html; charset=utf-8')
                except OSError:
                    self._send(500, f'{HTML} 이 없습니다.', 'text/plain; charset=utf-8')
            elif path == '/api/state':
                since = 0
                for part in qs.split('&'):
                    if part.startswith('since='):
                        try:
                            since = int(part[6:])
                        except ValueError:
                            pass
                snap = core.snapshot(since)
                snap["sim"] = bool(extra)
                self._send(200, json.dumps(snap, ensure_ascii=False), 'application/json')
            else:
                self._send(404, 'not found', 'text/plain')

        def do_POST(self):
            try:
                n = int(self.headers.get('Content-Length', '0'))
                body = json.loads(self.rfile.read(n) or b'{}')
            except Exception:
                self._send(400, '{"ok": false}', 'application/json')
                return
            if self.path in extra:
                try:
                    res = extra[self.path](body) or {"ok": True}
                except Exception as e:
                    res = {"ok": False, "error": repr(e)}
                self._send(200, json.dumps(res, ensure_ascii=False), 'application/json')
                return
            if self.path != '/api/cmd':
                self._send(404, 'not found', 'text/plain')
                return
            try:
                ok = core.command(str(body.get('cmd', '')), body.get('stop'))
            except Exception as e:
                core.error(f'패널 명령 처리 오류: {e!r}')
                ok = False
            self._send(200 if ok else 400, json.dumps({"ok": ok}), 'application/json')

    try:
        srv = ThreadingHTTPServer((host, port), Handler)
    except OSError as e:
        core.error(f'버튼 패널 서버를 못 띄웠습니다 ({host}:{port}): {e}. 터미널 입력은 그대로 됩니다.')
        return None
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    core.info(f'버튼 패널: http://localhost:{port}' + (f' (외부 접속 {host})' if host != '127.0.0.1' else ''))
    return srv


def terminal_loop(core, alive=lambda: True):
    """터미널 입력 (loop8 과 같은 명령)"""
    n = len(core.R)
    prompt = (f'\n입력 (호출 1~{n} / 도착지 d 번호 / 취소 c·cd 번호 / b 하차벨 / open close hold release'
              f' / e 비상정지 resume / status retry): ')
    while alive():
        print(prompt, end="", flush=True)
        try:
            raw = input().strip().lower()
        except EOFError:
            return
        parts = raw.split()
        if not parts:
            continue
        cmd, arg = parts[0], (parts[1] if len(parts) > 1 else '')
        if raw in ("b", "정차"):
            core.bell_button()
        elif cmd == "hold":
            core.door_open_button(held=True)
        elif cmd == "release":
            core.button_release()
        elif cmd in ("open", "o", "문열림"):
            core.door_open_button()
        elif cmd in ("close", "문닫힘"):
            core.door_close_button()
        elif cmd in ("e", "estop", "stop"):
            core.estop_press()
        elif cmd == "resume":
            core.estop_release()
        elif cmd == "retry":
            core.retry()
        elif cmd == "status":
            s = core.snapshot(10 ** 9)
            print(json.dumps({k: s[k] for k in ("state_ko", "cur", "goal_name", "requests", "bell",
                                                "await_dest", "uturn", "alert")}, ensure_ascii=False))
        elif cmd == "c":
            core.station_cancel(arg)
        elif cmd == "cd":
            core.dest_cancel(arg)
        elif raw in core.R.locations:
            core.station_button(raw)
        elif raw.startswith('d'):
            core.dest_button(raw[1:].strip())
        else:
            print(f'형식이 맞지 않습니다. 호출 1~{n}, 도착지 d 번호, 취소 c 번호 / cd 번호, 비상정지 e')
