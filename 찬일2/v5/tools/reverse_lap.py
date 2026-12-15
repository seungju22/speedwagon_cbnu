#!/usr/bin/env python3
"""반대 방향 한 바퀴 자동 시험 (CARLA, 녹화). 셔틀을 반대 방향으로 띄운 뒤에 돌린다.

    SHUTTLE_DIRECTION=reverse bash ~/speedwagon_cbnu/찬일2/v5/run_all.sh      # 터미널 1
    ~/campus_mobility_sim/.venv-carla/bin/python ~/speedwagon_cbnu/찬일2/v5/tools/reverse_lap.py --keep   # 터미널 2

    한 번에(켜기 -> 한 바퀴 -> 끄기): bash ~/speedwagon_cbnu/찬일2/v5/tools/run_reverse.sh

하는 일: 정문에서 시작해 정류장 호출 버튼을 순서대로 하나씩 누름
        (정문 -> 개성재 -> 도서관 북문 -> 도서관 남문 -> 후문 -> 양성재 -> 정문, 약 4 km)
        구간마다 걸린 시간, 정차 오차(목표점과 차 위치 거리), 막힘 여부를 적고 화면을 녹화함.
        막히면 [다시 시도]를 한 번 눌러 보고, 그래도 안 되면 그 구간을 실패로 적고 다음 정류장을 부름.
결과: ~/reverse_lap_<시각>/  (demo.mp4, result.txt, progress.txt, summary.md, shuttle/ 기록)
"""
import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import auto_demo                     # noqa: E402  녹화·버튼·기록 꺼내기를 같이 씀

SPEED_MS = 15 / 3.6
SLACK_S = 150          # 구간 예상 시간에 더하는 여유 (출발 준비, 정류장 앞 감속, 장애물)


def arrived(k):
    """k 에 도착: 문 열고 정차 중이거나, 정차를 마치고 k 에서 대기 중"""
    return lambda s: (s["state"] == "DWELL" and s.get("dwell_key") == k) or \
        (s["state"] == "IDLE" and s.get("cur") == k and not s.get("at_park"))


class Lap(auto_demo.Demo):
    def __init__(self, a):
        super().__init__(a)
        os.rmdir(self.out)                                    # auto_demo_ 폴더 대신 reverse_lap_ 폴더
        self.out = os.path.abspath(f"reverse_lap_{time.strftime('%m%d_%H%M%S')}")
        os.makedirs(self.out, exist_ok=True)

    def run(self):
        s = self.state()
        rid = s.get("route_id", "")
        if "reverse" not in rid and not self.a.any_route:
            self.say(f"지금 노선이 {rid} 입니다. 반대 방향으로 띄우세요: SHUTTLE_DIRECTION=reverse bash run_all.sh")
            return
        stops = {x["key"]: x for x in s["stops"]}
        order = [x["key"] for x in s["stops"]]                # 노선 순서 그대로 (반대 방향: 1 6 5 4 3 2)
        names = {k: v["name"] for k, v in stops.items()}
        auto_demo.NAME.update(names)
        cur = s.get("cur") or s.get("here") or order[0]
        i0 = order.index(cur) if cur in order else 0
        legs = [order[(i0 + j) % len(order)] for j in range(1, len(order) + 1)]
        self.say(f"노선 {rid} · 시작 {names.get(cur, cur)} · 순서 " + " -> ".join(names[k] for k in legs))
        prev = cur
        self.cmd("call", legs[0])                             # 첫 구간 출발
        for i, k in enumerate(legs):
            seg = self.leg_len(s, prev)
            limit = (seg / SPEED_MS if seg else 600) + SLACK_S
            self.say(f"== {names[prev]} -> {names[k]} ({seg:.0f} m, 최대 {limit:.0f}초 기다림)" if seg
                     else f"== {names[prev]} -> {names[k]}")
            t = time.time()
            got = self.wait(arrived(k), limit, f"{names[k]} 도착")
            if not got:
                st = self.state() or {}
                self.say(f"  막힘: 상태 {st.get('state')} · 알림 {st.get('alert') or '-'} · 다시 시도 1번")
                self.cmd("retry")
                got = self.wait(arrived(k), limit, f"{names[k]} 도착 (다시 시도 뒤)")
            nxt = legs[i + 1] if i + 1 < len(legs) else None
            if got:
                err = self.dist(got, (stops[k]["x"], stops[k]["y"]))
                self.result(f"{names[prev]} -> {names[k]}", True, f"{time.time() - t:.0f}초 · 정차 오차 {err:.2f} m")
                if nxt:
                    self.cmd("call", nxt)                     # 문 열려 있는 동안 다음 정류장을 불러 둠 -> 문 닫히면 바로 출발
                else:
                    self.wait(lambda s: not s.get("door_open"), 120, "문 닫힘")
            else:
                st = self.state() or {}
                p = st.get("pose") or {}
                self.result(f"{names[prev]} -> {names[k]}", False,
                            f"상태 {st.get('state')} · 위치 ({p.get('x', 0):.0f},{p.get('y', 0):.0f}) · {st.get('alert') or ''}")
                self.cmd("call_cancel", k)
                if nxt:
                    self.cmd("call", nxt)
            prev = k

    @staticmethod
    def leg_len(s, a):
        """a 에서 다음 정류장까지 노선 길이 (state 의 leg_m)"""
        for x in s["stops"]:
            if x["key"] == a:
                return x.get("leg_m")
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--keep", action="store_true", help="끝나도 CARLA·Autoware 를 끄지 않음")
    ap.add_argument("--any-route", action="store_true", help="반대 방향이 아니어도 돌림 (시험용)")
    a = ap.parse_args()
    d = Lap(a)
    if d.state() is None:
        sys.exit(f"패널({d.url})에 연결 안 됨: SHUTTLE_DIRECTION=reverse bash run_all.sh 가 떠 있는지 확인")
    d.start_record()
    time.sleep(2)
    try:
        d.run()
    except KeyboardInterrupt:
        d.say("중간에 멈춤")
    finally:
        d.finish()


if __name__ == "__main__":
    main()
