#!/usr/bin/env python3
"""CARLA 시연 장면: 셔틀이 도서관 모서리 유턴에 다가오면 맞은편 차로에서 차가 다가오게 한다 (유턴 대기 판단 시연).

    ~/campus_mobility_sim/.venv-carla/bin/python 찬일2/v5/tools/carla_oncoming.py [--trigger 45] [--speed 14] [--repeat 1]

- 자차 = role_name ego_vehicle (Autoware CARLA 브리지가 만든 차, 규민 scenario 스크립트와 같음)
- 자차가 유턴 들어가는 점에서 --trigger m 안에 오면, 유턴 나오는 점이 있는 차로(맞은편 안쪽 차로)의 --back m 뒤에 차를 만들어
  --speed km/h 로 유턴 자리 쪽으로 몰고, 유턴 자리를 지나 --pass m 가면 지움
- 차 모는 방법: CARLA BasicAgent(PythonAPI/carla/agents, 차선을 따라감). 못 불러오면 일정 속도(직선)로
- 지도 좌표 (x, y) -> CARLA (x, -y), 방향 yaw -> -yaw (규민 ped_tool 과 같음)
- 브리지가 동기 모드로 틱을 돌리는 동안 따로 띄움 (wait_for_tick 으로 따라감). 끝: Ctrl+C 또는 --timeout
아직 CARLA 에서 안 돌려 봄 (12/14). 처음 돌릴 때 차가 맞는 차로·방향에 생기는지 CARLA 화면으로 확인할 것
보행자 장면은 규민 도구를 씀: integration/scenario/dart_out.py --road 1415 --s 45 (도서관 길, 돌발 보행자)
"""
import argparse
import math
import os
import sys
import time

import carla

UTURN_ENTRY = (699.265, 649.578)     # config/uturns_v33zb.yaml library_corner (지도 좌표)
UTURN_EXIT = (698.273, 658.517)


def to_carla(xy, z=0.0):
    return carla.Location(x=xy[0], y=-xy[1], z=z)


def find_ego(world):
    for a in world.get_actors().filter("vehicle.*"):
        if a.attributes.get("role_name") == "ego_vehicle":
            return a
    return None


def load_agent():
    for base in (os.path.expanduser("~/carla/CARLA_0.9.15/PythonAPI/carla"), os.environ.get("CARLA_PYTHONAPI", "")):
        if base and os.path.isdir(os.path.join(base, "agents")) and base not in sys.path:
            sys.path.append(base)
    try:
        from agents.navigation.basic_agent import BasicAgent
        return BasicAgent
    except Exception as e:          # networkx 등이 없을 수 있음
        print(f"BasicAgent 못 불러옴 ({e}) -> 일정 속도로 몰기")
        return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trigger", type=float, default=45.0, help="자차가 유턴 들어가는 점에서 이만큼 안이면 차를 만듦 (m)")
    ap.add_argument("--back", type=float, default=35.0, help="유턴 나오는 점에서 이만큼 뒤(맞은편 차로 위쪽)에 만듦 (m)")
    ap.add_argument("--pass", dest="pass_m", type=float, default=40.0, help="유턴 자리를 지나 이만큼 가면 지움 (m)")
    ap.add_argument("--speed", type=float, default=14.0, help="km/h (안에서 m/s 로 바꿔 CARLA 에 넣음)")
    ap.add_argument("--repeat", type=int, default=1, help="몇 번 할지 (자차가 다시 유턴에 올 때마다)")
    ap.add_argument("--bp", default="vehicle.audi.a2")
    ap.add_argument("--timeout", type=float, default=3600.0)
    ap.add_argument("--host", default="localhost")
    a = ap.parse_args()

    client = carla.Client(a.host, 2000)
    client.set_timeout(20.0)
    world = client.get_world()
    cmap = world.get_map()
    entry = to_carla(UTURN_ENTRY)
    exit_wp = cmap.get_waypoint(to_carla(UTURN_EXIT), project_to_road=True, lane_type=carla.LaneType.Driving)
    start_wp = exit_wp.previous(a.back)[0]
    end_wp = exit_wp.next(a.pass_m)[0]
    print(f"맞은편 차: road {start_wp.road_id} lane {start_wp.lane_id} 에서 만들어 road {end_wp.road_id} 까지, "
          f"자차가 유턴 {a.trigger:.0f} m 안에 오면 출발")
    Agent = load_agent()
    bp = world.get_blueprint_library().find(a.bp)
    bp.set_attribute("role_name", "scenario_oncoming")

    t0, done, car, agent, armed = time.time(), 0, None, None, True
    try:
        while time.time() - t0 < a.timeout and done < a.repeat:
            world.wait_for_tick(10.0)
            ego = find_ego(world)
            if ego is None:
                continue
            d_ego = ego.get_location().distance(entry)
            if car is None:
                if armed and d_ego < a.trigger:
                    tf = start_wp.transform
                    tf.location.z += 0.5
                    car = world.try_spawn_actor(bp, tf)
                    if car is None:
                        print("만들 자리가 막혀 있음, 다음 틱에 다시")
                        continue
                    if Agent is not None:
                        agent = Agent(car, target_speed=a.speed,
                                      opt_dict={"ignore_traffic_lights": True, "ignore_stop_signs": True})
                        agent.set_destination(end_wp.transform.location)
                    else:
                        car.enable_constant_velocity(carla.Vector3D(a.speed / 3.6, 0.0, 0.0))   # 차 앞쪽으로
                    armed = False
                    print(f"[{time.strftime('%H:%M:%S')}] 맞은편 차 출발 (자차-유턴 {d_ego:.1f} m)")
                elif not armed and d_ego > a.trigger + 30:
                    armed = True                     # 자차가 멀어졌다 다시 오면 또 함
                continue
            if agent is not None:
                car.apply_control(agent.run_step())
            if car.get_location().distance(end_wp.transform.location) < 5.0 or \
                    (agent is not None and agent.done()):
                car.destroy()
                car, agent = None, None
                done += 1
                print(f"[{time.strftime('%H:%M:%S')}] 맞은편 차 지나감, 지움 ({done}/{a.repeat})")
    except KeyboardInterrupt:
        pass
    finally:
        if car is not None:
            car.destroy()


if __name__ == "__main__":
    main()
