# 성주 안전 감시 v2 + 판단(찬일2/v5) 통합판

원본: `성주/v2/nodes/safety_supervisor.py` (12/13). 원본은 건드리지 않았고, 이 폴더에 사본을 두고 판단과 붙이는 부분만 더함.
바꾼 줄은 모두 `[통합]` 표시. 판단 로직(Path, Supervisor.step, TTC 4단계, HOLD)은 그대로임.

## 바꾼 것과 까닭

| 바꾼 것 | 까닭 |
|---|---|
| 속도 제한을 **이 노드 하나만** 냄. 성주 `shuttle_node` 의 속도 정책(15 km/h, 정류장 30 m 안 8, 3 m 안 2 km/h)을 `policy_cap()` 으로 옮겨 안전 감시 제한과 **낮은 쪽**을 보냄 | 원본 두 노드가 같은 토픽에 따로 보내 나중 값이 앞 값을 덮을 수 있음 (원본 머리말의 "반드시 확인할 것") |
| 보내는 토픽을 `/planning/scenario_planning/max_velocity` → **`/planning/scenario_planning/max_velocity_candidates`** (`limit_topic` 파라미터) | `max_velocity` 는 Autoware `external_velocity_limit_selector` 의 **출력**이라, 거기에 바로 내면 선택기가 내는 값(API·계획 모듈 제한)과 서로 덮어씀. `_candidates` 는 선택기 입력이라 sender 별로 받아 가장 낮은 값을 고름. 해제 명령(`clear_velocity_limit`)도 원래 선택기 입력이라 짝이 맞음. **1.9.0 에서 확인 필요**: 안 되면 `--ros-args -p limit_topic:=/planning/scenario_planning/max_velocity` 로 원본처럼 |
| 정류장 접근 감속의 목표를 판단 상태 `/shuttle/judgement/state` 의 `goal` 로 | shuttle_node 의 정류장 3곳은 옛 v3.3d 좌표. 판단이 지금 가는 정류장을 알고 있음. 출발하고 40 m 달리기 전과 맞은편 차로(방향 60° 넘게 다름)에서는 안 줄임 |
| 탑승 감속은 안 함 (`passenger_kmh` 15) | 12/14 팀 결정. 성주 v2 `shuttle_node` 의 `PASSENGER_KMH = 10` 은 쓰지 않음. 다시 쓰려면 `POLICY["passenger_kmh"]` 만 바꾸면 판단의 `onboard_likely` 로 걸림 |
| `/shuttle/judgement/hold` 받기 (`JudgeHold`) | 판단의 유턴 대기. 속도 0 으로 세우고, 0.5 m/s 밑으로 떨어지면 원본 HOLD 처럼 게이트 비상정지로 붙잡음 (속도 0 만으로는 0.3 m/s 로 기어감, 원본 주석) . 자율주행 모드는 그대로 |
| `/shuttle/safety/state` 보내기 (JSON, 5 Hz) | 판단이 "이유 있는 정지"(BRAKE/EMERGENCY/HOLD)를 막힘과 구분해서 경로를 다시 걸지 않게. 원본 글자 상태 `/safety_supervisor/status` 도 그대로 보냄(정책·판단 정지 칸 더함) |
| `front_offset` 3.8 → 4.676 m | 스프린터 축거 3.661 + 앞 오버행 1.015 (규민 `s75_vehicle_info_sprinter.param.yaml`). 폭 1.988 m 라 `half_width` 1.0 은 그대로 |
| 경로 계획 토픽 두 개 다 받음 | 소스 빌드 main 은 `/planning/trajectory`, 1.9.0 컨테이너는 `/planning/scenario_planning/trajectory` (확인 필요) |
| 도착 기록용 정류장을 판단 노선 파일(동결 판 6곳)에서 | 옛 3곳 좌표 대신 |
| 감시 `enable off` 여도 운행 정책·판단 정지 요청은 냄 | 감시를 끄고 시험할 때도 정류장 감속·유턴 대기는 되어야 해서 |

## 성주 `shuttle_node` 는?
같이 띄울 때는 **안 띄움**. 호출·대기열·경로 설정·고착 재설정은 판단(v5)이, 속도 정책은 여기서, 비상정지는 판단 패널(정지 모드) + 안전 감시(게이트) 둘 다.
`pause`/`speed <km/h>` 직접 지정이 필요하면 `/safety_supervisor/cmd` 에 `set` 처럼 넣는 명령을 더하면 됨 (아직 안 함).

## 시험
```bash
cd 찬일2/v5
python3 -m pytest -q tests/test_integration.py   # ROS 없이: 정책 규칙, 판단 정지 붙잡기, 판단+감시 같이 (보행자 앞 정지·탑승 중 15 km/h·유턴)
bash run_all.sh                                   # CARLA 위 (frozen_up.sh 뒤)
```
가짜 시뮬레이터에서 같이 돌릴 때는 `shuttle/control_loop.py` 가 ROS 노드의 tick 과 같은 순서로 `Supervisor.step` + `policy_cap` + `JudgeHold` 를 부름.

## 성주가 확인해 줄 것
1. 1.9.0 에서 `_candidates` 로 낸 제한이 `max_velocity` 로 나오는지: `ros2 topic echo /planning/scenario_planning/max_velocity` (sender 가 선택기 이름으로 바뀌어 나옴). 된다면 shuttle_node 를 속도 정책 전용으로 살려도 낮은 쪽이 골라짐
2. 게이트 비상정지를 유턴 대기에 써도 되는지 (풀 때 자율주행이 그대로 이어지는지, MRM 이 안 걸리는지)
3. `config/autoware_launch_control.patch` 의 1.9.0 override 판 (AEB 점군 입력 끔, 회피 정책 auto, 여유 0 등). 특히 **AEB 점군 끔**은 판단 쪽에서는 결정 못 함
4. TTC·감속 값을 스프린터 기준으로 다시 (25쪽: 보행자 90% 검출 13 m ≈ 15 km/h 정지 거리 12.9 m)


## 12/15 찬일 추가: 앞 물체 뒤따라가기 (`follow`, [통합] 표시)

- 까닭: 원래 판단은 앞 물체가 "지금 선다"고 보고 TTC 를 v_plan(4 m/s) 바닥으로 재서, 천천히 가는 자전거 뒤에서는 BRAKE 로 떨어지고 간격이 standoff 근처까지 좁아짐
- 바꾼 것 (`assess_objects`): 회랑 안(a)에 있고 같은 방향 `follow_min_v`(0.8 m/s) 넘게 가는 물체는
  - 상대 속도 TTC(`gap / (v - vo_al)`)로 EMERGENCY(≤ t_emerg 또는 standoff x 0.6 안) / BRAKE(≤ t_brake 또는 standoff 안) 판단
  - 그 밖에는 `cap = min(safe, vo_al + follow_gain x (gap - want))`, `want = standoff + follow_headway x vo_al`, `safe` = 앞 물체가 `follow_a`(1 m/s²)로 설 때 남는 거리로 편안히 설 수 있는 속도
  - 이 물체는 (b) 이동 예측 충돌 판단에서 뺌 (같은 방향이면 늘 "만남"으로 나와 BRAKE 가 걸림)
  - 이유 글자: `FOLLOW:<id> v=11km/h gap=7.8m want=7.5m`
- 새 값: `follow=1, follow_min_v=0.8, follow_headway=1.5, follow_gain=0.4, follow_a=1.0`. `follow=0` 이면 원래와 같음
- 성주 확인해 줄 것: 스프린터 실제 감속·제어 지연으로 headway·follow_a 가 괜찮은지, Autoware 쪽 앞차 따라가기와 겹칠 때 떨림이 없는지
