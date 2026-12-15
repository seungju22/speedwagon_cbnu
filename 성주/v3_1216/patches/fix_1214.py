import sys, pathlib
base = pathlib.Path(sys.argv[1])
def edit(rel, pairs):
    p = base / rel
    s = p.read_text(encoding="utf-8")
    for old, new, n in pairs:
        c = s.count(old)
        if c != n:
            sys.exit(f"FAIL {rel}: expected {n} got {c}: {old[:50]!r}")
        s = s.replace(old, new)
    p.with_suffix(p.suffix + ".bak1214").write_text(p.read_text(encoding="utf-8"), encoding="utf-8")
    p.write_text(s, encoding="utf-8")
    print("OK", rel)
edit("shuttle/core.py", [
    ("        self.stuck_stage = 0\n        self.disengaged_t = 0.0",
     "        self.stuck_stage = 0\n        self.free_t = 0.0\n        self.disengaged_t = 0.0", 1),
    ("self.stuck_t, self.stuck_stage, self.alert = 0.0, 0, None",
     "self.stuck_t, self.stuck_stage, self.alert, self.free_t = 0.0, 0, None, 0.0", 2),
    ("self.stuck_t, self.stuck_stage, self.stop_why = 0.0, 0, None",
     "self.stuck_t, self.stuck_stage, self.stop_why, self.free_t = 0.0, 0, None, 0.0", 1),
    ("            if why != self.stop_why:",
     "            self.free_t = 0.0\n            if why != self.stop_why:", 1),
    ("        self.stop_why = None\n        if self.stuck_t >= P.STUCK_SEC and self.stuck_stage == 0:",
     "        self.stop_why = None\n        self.free_t += dt\n        if self.free_t >= P.STUCK_SEC and self.stuck_stage == 0:", 1),
])
edit("control/safety_supervisor.py", [
    ('            if (now - self.still_since > c["stall_s"] and d.tier == 0',
     '            if d.tier != 0 or getattr(self, "free_since", None) is None:\n'
     '                self.free_since = now\n'
     '            if (now - self.free_since > c["stall_s"] and d.tier == 0', 1),
    ("            self.still_since = None\n            self.stall_warned = False",
     "            self.still_since = None\n            self.free_since = None\n            self.stall_warned = False", 1),
    ("    rclpy.init()\n    node = SupervisorNode()",
     "    try:\n        from rclpy.signals import SignalHandlerOptions\n"
     "        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)\n"
     "    except ImportError:\n        rclpy.init()\n    node = SupervisorNode()", 1),
    ("        node.release()\n        node.f_tick.close()",
     "        try:\n            node.release()\n        except Exception as e:\n            print('release failed:', e)\n        node.f_tick.close()", 1),
])
