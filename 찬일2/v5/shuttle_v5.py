#!/usr/bin/env python3
"""셔틀 v5 ROS 노드: 판단 로직(shuttle/core.py) + Autoware AD API(shuttle/backend_ros.py) + 웹 패널 + CARLA 표시.

플래닝 시뮬레이터에서도, CARLA 위 Autoware 에서도 같은 파일로 돈다.
    python3 shuttle_v5.py                         # 스프린터 노선(기본), 패널 http://localhost:8765
    SHUTTLE_MAP=v33d python3 shuttle_v5.py        # 옛 판 v3.3d 노선 (기본은 동결 판 v3.3zb·v33k)
    SHUTTLE_CARLA_DRAW=0                           # CARLA 글자 표시 끄기 (플래닝 시뮬레이터)
    SHUTTLE_OPERATION=circulate                    # 호출 없어도 계속 순환
환경 변수 전체는 README.md
"""
import datetime
import json
import os
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from shuttle.backend_ros import RosBackend
from shuttle.core import Params, ShuttleCore, PARK
from shuttle.panel import start_panel_server, terminal_loop
from shuttle.stops import Route, load_park

ENV = os.environ.get


def params_from_env():
    kw = {}
    for name in ("OPERATION", "IDLE_MODE", "IDLE_HOME", "NO_DEST_POLICY", "INITIAL_KEY"):
        if ENV("SHUTTLE_" + name):
            kw[name] = ENV("SHUTTLE_" + name)
    for name in ("DWELL_SEC", "STUCK_SEC", "STUCK_ALERT_SEC", "UTURN_APPROACH_M", "UTURN_CLEAR_SEC",
                 "UTURN_CHECK_R", "EST_SPEED", "NEAR_GOAL_M", "NEAR_GOAL_SEC", "PLANNER_DEAD_SEC",
                 "ROUTE_CHANGE_MIN_SEC"):
        if ENV("SHUTTLE_" + name):
            kw[name] = float(ENV("SHUTTLE_" + name))
    for name in ("WATCHDOG", "UTURN_GATE"):
        if ENV("SHUTTLE_" + name):
            kw[name] = ENV("SHUTTLE_" + name) != "0"
    if kw.get("IDLE_HOME") in ("", "none", "None"):
        kw["IDLE_HOME"] = None
    if ENV("SHUTTLE_DIRECT_LEGS") is not None:   # [sungju 12/15j] e.g. "4-6,3-6" ; "" = no shortcuts
        dv = ENV("SHUTTLE_DIRECT_LEGS").strip()   # [sungju 12/15k] all / none / "4-6,3-6"
        kw["DIRECT_LEGS"] = dv if dv in ("all", "none") else {tuple(x.split("-")) for x in dv.split(",") if "-" in x}
    if ENV("SHUTTLE_DIRECTION") == "reverse" and ENV("SHUTTLE_REVERSE_DIRECT") != "1":
        # 성주 최단 경로 예외(DIRECT_ON·DIRECT_XY)는 정방향 구간 기준이라, 반대 방향(3-2, 2-1 등)에 쓰면
        # 도서관 남문·정방향 경유점을 거쳐 엉뚱하게 돎 -> 반대 방향은 노선 파일 경로 그대로 (정방향은 영향 없음)
        kw["DIRECT_LEGS"] = "none"
    kw["IDLE_PARK"] = load_park()
    return Params(**kw)


class ShuttleNode(Node):
    def __init__(self):
        super().__init__('shuttle_node')
        self.route = Route()
        self.get_logger().info(f'노선 {self.route.id} ({self.route.path}), 한 바퀴 {self.route.loop_m:.0f} m, '
                               f'유턴 {[u["name"] for u in self.route.uturns]}, 구간 경유점 {len(self.route.seg_vias)}곳')
        if os.environ.get("SHUTTLE_DIRECTION") == "reverse":
            self.get_logger().info('반대 방향 노선 (2대 운행의 B 셔틀)')
        self.backend = RosBackend(self)
        lg = self.get_logger()
        self.core = ShuttleCore(self.route, self.backend, params_from_env(),
                                on_log=lambda lv, tx: (lg.error if lv == "error" else lg.warn if lv == "warn"
                                                       else lg.info)(tx))
        P = self.core.P
        if P.IDLE_MODE == "park" and not P.IDLE_PARK:
            self.core.info(f'대기 칸(config/park.yaml)이 아직 없어 할 일이 없으면 {self.core.kname(P.IDLE_HOME)}에서 기다립니다.')
        if self.core.P.UTURN_GATE and not self.backend.objects_ok:
            self.core.warn('인지 메시지(PredictedObjects)를 못 불러와 유턴 판단은 "물체 없음"으로 돕니다.')
        self.marker_pub = self.create_publisher(MarkerArray, '/shuttle/markers', 10)
        self.state_pub = self.create_publisher(String, '/shuttle/judgement/state', 10)   # 제어(성주)가 읽음
        self.create_timer(0.5, self.on_tick)
        self.log_path = os.path.join(ENV("SHUTTLE_LOG_DIR", "/tmp/shuttle"),
                                     f'shuttle_log_{datetime.datetime.now():%m%d_%H%M%S}.jsonl')
        self.last_flush, self.flushed = time.time(), 0

    def on_tick(self):
        self.core.tick()
        self.publish_markers()
        self.publish_state()
        if time.time() - self.last_flush > 30.0:
            self.flush_log()

    def flush_log(self):
        self.last_flush = time.time()
        new = self.core.log[self.flushed:]
        if not new:
            return
        try:
            os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
            with open(self.log_path, 'a', encoding='utf-8') as f:
                for e in new:
                    f.write(json.dumps(e, ensure_ascii=False) + '\n')
            self.flushed += len(new)
        except OSError as e:
            self.get_logger().warn(f'기록 저장 실패: {e}')

    def publish_state(self):
        """판단 상태 -> 제어. 형식은 INTERFACE.md (core.judgement_state)"""
        self.state_pub.publish(String(data=json.dumps(self.core.judgement_state(), ensure_ascii=False)))

    def publish_markers(self):
        s = self.core.snapshot(since=10 ** 9)
        R = self.route
        stamp = self.get_clock().now().to_msg()
        arr = MarkerArray()

        def mk(ns, mid, mtype, frame='map'):
            m = Marker()
            m.header.frame_id = frame
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        st = s["state"]
        for i, k in enumerate(R.order):
            x, y, qz, qw = R.locations[k]["goal"]
            req = s["requests"].get(k)
            lines = [f"{k} {R.locations[k]['en']}"]
            if st == "DWELL" and k == s["dwell_key"]:
                rgba = (0.1, 0.85, 0.2, 0.9)
                lines.append(f"DOOR OPEN {s['dwell_left']:.0f}s" + (" HOLD" if s["door_held"] else ""))
            elif st == "IDLE" and k == s["here"]:
                rgba = (0.15, 0.45, 1.0, 0.6)
                lines.append("DOOR CLOSED" + (" · PRESS DEST" if s["await_dest"] else " · IDLE"))
            elif k == s["goal"] and st in ("MOVING", "STARTING", "HALTED", "ESTOP"):
                rgba = (0.15, 0.45, 1.0, 0.9)
                lines.append("NEXT STOP")
            elif req:
                rgba = (1.0, 0.85, 0.1, 0.85)
            else:
                rgba = (0.6, 0.6, 0.6, 0.5)
            if req:
                lines.append(" + ".join(t for t, on in (("WAITING", req["station"]), ("GET OFF", req["dest"])) if on))
            disc = mk('stop_disc', i, Marker.CYLINDER)
            disc.pose.position.x, disc.pose.position.y, disc.pose.position.z = x, y, 0.1
            disc.scale.x = disc.scale.y = 8.0
            disc.scale.z = 0.2
            disc.color.r, disc.color.g, disc.color.b, disc.color.a = rgba
            arr.markers.append(disc)
            arrow = mk('stop_dir', i, Marker.ARROW)
            arrow.pose.position.x, arrow.pose.position.y, arrow.pose.position.z = x, y, 0.4
            arrow.pose.orientation.z, arrow.pose.orientation.w = qz, qw
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 6.0, 1.0, 1.0
            arrow.color.r = arrow.color.g = arrow.color.b = arrow.color.a = 1.0
            arr.markers.append(arrow)
            label = mk('stop_text', i, Marker.TEXT_VIEW_FACING)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, 8.0
            label.scale.z = 5.0
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = "\n".join(lines)
            arr.markers.append(label)
        for i, u in enumerate(R.uturns):
            c = mk('uturn_check', i, Marker.CYLINDER)
            c.pose.position.x, c.pose.position.y, c.pose.position.z = u["mid"][0], u["mid"][1], 0.05
            c.scale.x = c.scale.y = 2 * self.core.P.UTURN_CHECK_R
            c.scale.z = 0.05
            waiting = s["uturn"] and s["uturn"]["name"] == u["name"] and s["uturn"]["status"] == "wait"
            c.color.r, c.color.g, c.color.b, c.color.a = ((1.0, 0.3, 0.2, 0.25) if waiting else (0.5, 0.5, 0.5, 0.08))
            arr.markers.append(c)
        goal = 'PARK' if s["goal"] == PARK else (R.locations[s["goal"]]['en'] if s["goal"] in R.locations else '-')
        car = mk('shuttle_status', 0, Marker.TEXT_VIEW_FACING, frame='base_link')
        car.pose.position.z = 6.0
        car.scale.z = 2.5
        car.color.r, car.color.g, car.color.b, car.color.a = ((1.0, 0.2, 0.2, 1.0) if st == "ESTOP"
                                                              else (1.0, 1.0, 0.3, 1.0))
        car.text = (("!! EMERGENCY STOP !!" if st == "ESTOP" else f"SHUTTLE {st}")
                    + (f" -> {goal}" if st in ("MOVING", "STARTING") else "")
                    + ("\nU-TURN WAIT" if s["hold"] else "")
                    + ("\nPRESS DESTINATION" if s["await_dest"] else "")
                    + ("\nBELL: NEXT STOP" if s["bell"] else "")
                    + (f"\n{s['alert']}" if s["alert"] else ""))
        arr.markers.append(car)
        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = ShuttleNode()
    core = node.core
    start_panel_server(core, ENV("SHUTTLE_UI_HOST", "127.0.0.1"), int(ENV("SHUTTLE_UI_PORT", "8765")))
    if ENV("SHUTTLE_CARLA_DRAW", "1") != "0":
        from shuttle.carla_overlay import CarlaOverlay
        CarlaOverlay(core, ENV("CARLA_HOST", "localhost"), int(ENV("CARLA_PORT", "2000")), alive=rclpy.ok)
    threading.Thread(target=terminal_loop, args=(core, rclpy.ok), daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.flush_log()
    print(f'기록: {node.log_path}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
