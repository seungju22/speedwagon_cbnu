#!/usr/bin/env python3
# 세션107 c2: docs/demo/tools_c/demo_xkey.py 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션105b: docs/demo/tools 사본(바꾼 것 없음)
"""세션105 시연 묶음: 이름으로 찾은 X 창(XWayland)에 키 하나를 XTest 로 누름(사람 없는 리허설에서 둘러보기 Space 시작 시험용)
- 창 찾기: xwininfo -root -tree 에서 이름이 든 줄의 창 id. --wait 초 동안 기다림
- 그 창을 올리고 입력 초점을 준 뒤 XTestFakeKeyEvent(누름·뗌). 발표 때는 사람이 Space 를 누르므로 이 도구는 안 씀
- 설치 없이 ctypes 로 libX11.so.6·libXtst.so.6 만 씀
사용: python3 docs/demo/tools/demo_xkey.py --name "CBNU 둘러보기 길" --key space [--wait 60]"""
import argparse, ctypes, re, subprocess, sys, time
ap = argparse.ArgumentParser(); ap.add_argument("--name", required=True); ap.add_argument("--key", default="space"); ap.add_argument("--wait", type=float, default=60)
a = ap.parse_args()
def find():
    out = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True, text=True).stdout
    for ln in out.splitlines():
        if a.name in ln:
            m = re.search(r"(0x[0-9a-f]+)", ln)
            if m and "has no name" not in ln: return int(m.group(1), 16)
    return None
t0 = time.time(); wid = None
while wid is None and time.time() - t0 < a.wait:
    wid = find(); wid is None and time.sleep(1)
if wid is None: print("xkey: 창 없음", a.name); sys.exit(2)
X = ctypes.cdll.LoadLibrary("libX11.so.6"); T = ctypes.cdll.LoadLibrary("libXtst.so.6")
X.XOpenDisplay.restype = ctypes.c_void_p; X.XStringToKeysym.restype = ctypes.c_ulong; X.XKeysymToKeycode.restype = ctypes.c_ubyte
X.XKeysymToKeycode.argtypes = [ctypes.c_void_p, ctypes.c_ulong]; X.XRaiseWindow.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
X.XSetInputFocus.argtypes = [ctypes.c_void_p, ctypes.c_ulong, ctypes.c_int, ctypes.c_ulong]; X.XFlush.argtypes = [ctypes.c_void_p]
X.XSync.argtypes = [ctypes.c_void_p, ctypes.c_int]; X.XCloseDisplay.argtypes = [ctypes.c_void_p]
T.XTestFakeKeyEvent.argtypes = [ctypes.c_void_p, ctypes.c_uint, ctypes.c_int, ctypes.c_ulong]
d = X.XOpenDisplay(None)
if not d: print("xkey: 디스플레이 못 엶"); sys.exit(2)
X.XRaiseWindow(d, wid); X.XSetInputFocus(d, wid, 2, 0); X.XSync(d, 0); time.sleep(0.5)
kc = X.XKeysymToKeycode(d, X.XStringToKeysym(a.key.encode()))
T.XTestFakeKeyEvent(d, kc, 1, 0); X.XFlush(d); time.sleep(0.08); T.XTestFakeKeyEvent(d, kc, 0, 0); X.XFlush(d); X.XSync(d, 0); X.XCloseDisplay(d)
print(f"xkey: {a.key} -> 창 0x{wid:x} ({a.name}), 기다림 {time.time() - t0:.1f} s")
