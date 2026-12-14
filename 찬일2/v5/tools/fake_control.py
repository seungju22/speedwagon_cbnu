#!/usr/bin/env python3
"""가짜 제어 노드: 성주 safety_supervisor 가 올라오기 전에 판단↔제어 연결을 시험한다 (INTERFACE.md 약속대로).

    python3 tools/fake_control.py          # Autoware 와 셔틀 v5 가 떠 있는 상태에서 (컨테이너 안 또는 ROS source 한 터미널)

하는 일
  - /shuttle/safety/state 를 1초에 5번 보냄 (기본 CRUISE)
  - /shuttle/judgement/hold 를 받으면: hold=true -> 상태 HOLD + 정지 모드, false -> CRUISE + 자율주행 전환
    (진짜 제어는 정지 모드 대신 속도 제한 0 으로 세울 것)
  - /shuttle/judgement/state 를 받아 터미널에 한 줄씩 보여 줌
  - 터미널 입력: cruise / caution / brake / emergency / hold [이유]  -> 그 상태를 보냄 (막힘 감지 시험용)
"""
import json
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import String
from autoware_adapi_v1_msgs.srv import ChangeOperationMode


class FakeControl(Node):
    def __init__(self):
        super().__init__('fake_shuttle_control')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(String, '/shuttle/safety/state', 10)
        self.create_subscription(String, '/shuttle/judgement/hold', self.on_hold, latched)
        self.create_subscription(String, '/shuttle/judgement/state', self.on_state, 10)
        self.cli_stop = self.create_client(ChangeOperationMode, '/api/operation_mode/change_to_stop')
        self.cli_auto = self.create_client(ChangeOperationMode, '/api/operation_mode/change_to_autonomous')
        self.state, self.reason = "CRUISE", ""
        self.last_line = ""
        self.create_timer(0.2, self.tick)

    def tick(self):
        self.pub.publish(String(data=json.dumps({"state": self.state, "reason": self.reason}, ensure_ascii=False)))

    def on_hold(self, msg):
        d = json.loads(msg.data)
        if d.get("hold"):
            self.state, self.reason = "HOLD", d.get("reason", "")
            self.cli_stop.call_async(ChangeOperationMode.Request())
            print(f'[제어] 판단이 정지 유지 요청: {self.reason}')
        elif self.state == "HOLD":
            self.state, self.reason = "CRUISE", ""
            self.cli_auto.call_async(ChangeOperationMode.Request())
            print('[제어] 정지 유지 해제')

    def on_state(self, msg):
        d = json.loads(msg.data)
        g = d.get("goal") or {}
        line = f'[판단] {d["state"]} 목표 {g.get("name", "-")} {g.get("dist_m", "")} m 탑승 {d["onboard_likely"]} 유턴대기 {d["hold"]}'
        if line != self.last_line:
            self.last_line = line
            print(line)


def main():
    rclpy.init()
    n = FakeControl()

    def keys():
        while rclpy.ok():
            try:
                parts = input().split(maxsplit=1)
            except EOFError:
                return
            if parts and parts[0].upper() in ("CRUISE", "CAUTION", "BRAKE", "EMERGENCY", "HOLD"):
                n.state, n.reason = parts[0].upper(), (parts[1] if len(parts) > 1 else "")
                print(f'[제어] 상태 {n.state} {n.reason}')
    threading.Thread(target=keys, daemon=True).start()
    print('가짜 제어 노드. 입력: cruise / caution / brake / emergency / hold [이유]')
    rclpy.spin(n)


if __name__ == '__main__':
    main()
