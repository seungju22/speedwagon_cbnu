# 판단(찬일) ↔ 제어(성주) 연결 약속

2026-11-24 판, 12/14 성주 v2(12/13) 와 붙임. 붙인 판은 `control/safety_supervisor.py` (설명 `control/README.md`).
판단만 띄우고 성주 원본 v2 를 따로 띄워도 판단은 원본 글자 상태 `/safety_supervisor/status` 를 읽어 정지 이유로 씀.

## 누가 무엇을 하나

| 일 | 맡는 쪽 | 비고 |
|---|---|---|
| 어느 정류장으로 갈지, 경로 설정·변경(`/api/routing/*`) | **판단만** | 둘이 경로를 걸면 서로 덮어씀 |
| 버튼(호출·도착지·하차벨·문), 정차 시간, 대기 장소 | 판단 | |
| 유턴 앞 맞은편 차 판단 | 판단 (세우는 건 제어에 요청) | |
| 막힘 감지 → 경로 다시 걸기 | **판단만** | 성주 `shuttle_node` 의 "고착 시 경로 재설정"은 끔 |
| 구간 속도 상한, 정류장 접근 감속(30 m 8 km/h, 3 m 2 km/h), 커브 감속 | 제어 | |
| 안전 감시(TTC 4단계, HOLD), 게이트 비상정지 | 제어 | |
| 패널 비상정지 버튼 | 판단 (정지 모드 전환) | 제어 비상정지와 따로 둘 다 동작 |
| 반대 차선 경계 공유 지도 | 맵(규민) 지도 만드는 과정 안에 `share_bounds.py` | 사본 지도로 따로 두지 않기 |

## 토픽

| 토픽 | 형식 | 보내는 쪽 → 받는 쪽 | 주기 | 내용 |
|---|---|---|---|---|
| `/shuttle/judgement/state` | `std_msgs/String` (JSON) | 판단 → 제어 | 2 Hz | 아래 예시 |
| `/shuttle/judgement/hold` | `std_msgs/String` (JSON), **latched** | 판단 → 제어 | 바뀔 때 | `{"hold": true, "reason": "uturn:library_corner"}` / `{"hold": false}` |
| `/shuttle/safety/state` | `std_msgs/String` | 제어 → 판단 | 5 Hz 이상 | `"CRUISE"` 또는 `{"state": "HOLD", "reason": "보행자"}`. 상태는 CRUISE / CAUTION / BRAKE / EMERGENCY / HOLD |
| `/api/planning/velocity_factors` | Autoware AD API | Autoware → 판단 | | 차를 세운 이유 (횡단보도·장애물 등). 판단이 막힘과 구분하는 데 씀 |

`/shuttle/judgement/state` 예시
```json
{"state": "MOVING", "door_open": false,
 "goal": {"key": "3", "name": "후문", "x": 890.6, "y": 341.3, "qz": -0.31, "qw": 0.95, "dist_m": 41.3, "stop": true, "leg_m": 812.0},
 "onboard_likely": true, "hold": false, "uturn": null, "estop": false,
 "operation": "demand", "route": "circulation_v33k_sprinter", "alert": null}
```
- `goal.leg_m`: 이번 구간 출발 뒤 달린 거리 (한 바퀴 돌아 같은 정류장으로 갈 때 출발 직후 접근 감속을 안 하게)
- `goal.stop` 이 false 면 대기 장소로 가는 길이나 순환 운행의 빈 바퀴 (문 안 엶). 접근 감속은 그래도 해도 됨
- `onboard_likely`: 차 안 도착지·하차벨이 눌려 있거나 도착지를 기다리는 중 → 사람이 타 있을 가능성. 탑승 속도 상한에 쓸 수 있음 (12/14: 상한 없음, 15 km/h 그대로)
- `state`: IDLE / STARTING / MOVING / DWELL / HALTED / ESTOP

## 판단이 기대하는 제어 동작

1. **정지 유지 요청**: `/shuttle/judgement/hold` 가 `hold: true` 면 속도 상한 0으로 세우고(정지 모드로 바꾸지 말 것: 자율주행 유지),
   `/shuttle/safety/state` 를 `{"state": "HOLD", "reason": "판단 요청: ..."}` 로 보냄. `hold: false` 가 오면 풀기.
   판단 쪽은 제어가 살아 있으면(상태 토픽이 2초 안에 왔고 hold 토픽을 구독 중) 이 방법을 쓰고, 아니면 예전처럼 정지 모드로 세움
   (`SHUTTLE_HOLD_VIA=auto|control|stop`).
2. **제어 상태 보내기**: 판단은 BRAKE / EMERGENCY / HOLD 동안 차가 서 있어도 막힘으로 보지 않음 (경로 다시 걸기 안 함).
   90초 넘으면 패널에 "안전 감시 정지 유지 (보행자) 때문에 90초 넘게 서 있음" 경고만 띄움.
3. **경로는 건드리지 않기**: 성주 `shuttle_node` 의 `call`/`boarded`/대기열/`RETURN_HOME`/고착 재설정은 판단과 같이 띄울 때 끔.
   속도 정책(`speed`)과 비상정지 부분만 살림.

## 성주 쪽에서 바꿀 것

- [x] `safety_supervisor`: `/shuttle/safety/state` 보내기, `/shuttle/judgement/hold` 받아서 속도 0 + HOLD (12/14 통합판)
- [x] 속도 정책: 정류장 접근 감속의 목표를 `/shuttle/judgement/state` 의 `goal` 로 (통합판 `policy_cap`)
- [x] `shuttle_node` 끄기: 같이 띄울 때 안 띄움. 속도 정책은 통합판으로 옮김 (같은 토픽 두 발행자 문제)
- [x] 경계 공유 지도: 규민 v3.3zb 에 들어감 (반대 차선 공유 경계 454곳)
- [ ] 스프린터로 TTC·감속 다시 맞추기 (앞 길이 4.676 m 만 바꿈. 25쪽 ④: 보행자 90% 검출 13 m ≈ 15 km/h 정지 거리 12.9 m)
- [ ] `autoware_launch_control.patch` 1.9.0 override 판

## 성주 코드 없이 시험 (가짜 제어)

```bash
# 터미널 A: bash 찬일2/v5/frozen_up.sh             (CARLA + Autoware 동결 판)
# 터미널 B: bash 찬일2/v5/run_v5.sh                 (셔틀 판단 노드 + 패널)
# 터미널 C: 가짜 제어 노드 (상태 보내기, 정지 유지 요청 받기)
docker exec -it -u 1000:1000 i1_aw bash -c 'source /opt/autoware/setup.bash; python3 /tmp/shuttle_v5/tools/fake_control.py'
#   입력 hold 보행자 -> 패널에 "잠시 정지 · 안전 감시 정지 유지 (보행자)", 막힘 경고 안 뜸
#   입력 cruise      -> 다시 출발
```
가짜 시뮬레이터에서는 `tests/test_scenarios.py` 의 `test_crosswalk_stop_is_not_stuck`, `test_safety_hold_too_long_alerts_with_reason`,
`test_uturn_hold_through_control_keeps_autonomous` 가 같은 약속을 시험함.
