# v5: 셔틀 판단 로직 분리 + 막힘 감지 + 유턴 판단 + 가짜 시뮬레이터

loop8 두 판(플래닝 시뮬레이터판 `v4/shuttle_v2_loop8.py`, CARLA판 `v4/shuttle_v2_loop8_carla.py`)을 하나로 합치고,
CARLA·Autoware 없이도 셔틀 판단 로직을 돌려 볼 수 있게 나눈 판. 2026-11-21, 11-24 스프린터 기본 + 제어(성주) 연결부 추가.

## 12/14 판: 동결 지도 + 성주 v2 통합

| | 내용 |
|---|---|
| **동결 판 지도** | 규민 handoff4(11/27): 도로망 v3.26 · Lanelet2 v3.3zb · 승강장 v33k · 스프린터. 노선 `config/routes/circulation_v33k_r1_sprinter.yaml`(한 바퀴 3,430.5 m). 옛 v3.3d 파일은 `config/routes/old_v33d/` (`SHUTTLE_MAP=v33d`) |
| **구간 경유점** | v33k 노선 구간 2(양성재 → 후문)에 꼭 지나야 하는 점(T자 삼거리, 없으면 Autoware 가 구불길로 감)이 생김. 경로를 걸 때마다 끼우고, 이미 지난 뒤 경로를 다시 걸 때는 뺌(넣으면 되돌아감) |
| **유턴** | 후문 섬 유턴은 막힘(현장 확인, s88). 남은 건 도서관 모서리(lanelet 52803) 하나. 유턴 뽑는 도구가 `*_uturn` 태그를 다 보고 `_blocked` 는 뺌 |
| **목표 앞 정지 = 도착** | (기준 7 m·6초, 12/14 결정) 규민 handoff: Autoware 가 목표 4.5~6 m 앞에서 서고 도착 신호를 안 주는 쌍이 있음 → 목표 7 m 안에서 6초 서 있고 다른 정지 이유가 없으면 도착으로 처리(정지 모드, 문 엶, 기록 `arrive_near`) |
| **계획 컨테이너 죽음** | 자율주행 중 경로 계획 출력(trajectory)이 3초 끊기면 정지 모드 + 패널 경고 + 멈춤. Autoware 를 다시 띄운 뒤 재시도(retry) 하면 남은 정류장으로 경로를 다시 검 |
| **경로 변경 간격** | 경로 변경 사이 최소 4초 (연달아 넣으면 계획 쪽이 꼬이거나 죽음) |
| **성주 v2 통합** | `control/safety_supervisor.py` = 성주 v2 안전 감시 + 판단 연결(바꾼 곳 `[통합]` 표시, 설명 `control/README.md`). 속도 제한을 이 노드 하나가 냄(성주 shuttle_node 의 속도 정책을 옮김, 탑승해도 15 km/h), 판단 정지 요청 받음, `/shuttle/safety/state` 보냄, 스프린터 앞 길이 4.676 m |
| **같이 시험** | 가짜 시뮬레이터에서 판단 + 안전 감시를 같이 돌림 (`Sim(control=True)`, `tests/test_integration.py`): 보행자 앞 정지·탑승 중 15 km/h·정류장 접근 8 km/h·유턴 정지 요청 |
| **한 번에 띄우기** | `frozen_up.sh`(동결 판 CARLA+Autoware, 운행 안 함) → `run_all.sh`(안전 감시 + 판단 + 패널) |

## 바뀐 것

| | 내용 |
|---|---|
| 하나로 합침 | 플래닝 시뮬판의 비상정지·버튼 취소·하차벨 분리·대기 장소 + CARLA판의 웹 패널·CARLA 글자 표시. 같은 파일로 플래닝 시뮬레이터·CARLA 둘 다 |
| 판단 로직 분리 | `shuttle/core.py` 는 ROS 를 모름. Autoware 와 말하는 건 `backend_ros.py`, 시험용 가짜는 `backend_mock.py` |
| 노선 파일 직접 읽기 | 좌표를 코드에 적지 않고 규민 노선 파일(`config/routes/`)을 읽음. **기본은 스프린터**(문 기준 목표점), `SHUTTLE_VEHICLE=prius` 면 프리우스 |
| **제어(성주) 연결** | `INTERFACE.md` 약속대로: 판단 상태·유턴 정지 요청을 보내고, 안전 감시 상태를 받음. 제어가 있으면 유턴 대기를 정지 모드 대신 속도 0 요청으로. 성주 코드 전에는 `tools/fake_control.py` 로 시험 |
| **이유 있는 정지 구분** | 안전 감시 BRAKE/EMERGENCY/HOLD 나 Autoware 정지 이유(횡단보도·앞 장애물 등)로 서 있으면 막힘으로 안 봄 (경로 다시 걸기 안 함, 90초 넘으면 이유와 함께 경고). 패널에 "잠시 정지 · 횡단보도" |
| 속도 정책 반영 | 가짜 시뮬레이터가 제어 속도 정책(정류장 30 m 전 8 km/h, 3 m 전 2 km/h)을 따름. 도착 예상 시간에 정차마다 16초를 더함 (가짜 시뮬레이터에서 오차 0초로 맞춤, CARLA 에서 다시 잴 것) |
| **막힘 감지** | 주행 중 ① 정류장이 아닌데 20초 서 있으면 경로 다시 걸기, 40초면 패널에 "원격 확인" 경고 ② 자율주행이 3초 풀려 있으면 다시 전환 ③ 경로가 사라지면 남은 정류장으로 다시 설정 |
| **유턴 판단** | (12/14: 도서관 모서리 하나) 유턴 25 m 앞에서 물체 종류·움직임을 보고 판단. 대부분은 그냥 돌고, 움직일 만한 것만 기다림 (아래 표). 노선 파일 note 의 "맞은편 차가 안 올 때 돌림 = 판단 쪽 몫" |
| **2대 운행** | A 정방향 / B 반대 방향(`SHUTTLE_DIRECTION=reverse`). 반대 방향 노선은 지도에서 직접 만든 후보(`config/routes/circulation_v33d_reverse*.yaml`). 정류장 ▲ = A, ▼ = B. 같은 승강장(개성재·도서관 북문) 양보, 다른 셔틀을 유턴 판단 물체로 봄 |
| **대기 칸** | `IDLE_MODE=park` 가 기본. 칸 좌표는 `config/park.yaml`, 지금 지도에는 칸이 없어 개성재로 감 |
| 운행 방식 | `SHUTTLE_OPERATION=demand`(호출 있을 때만, 기존) / `circulate`(호출 없어도 계속 순환) |
| 기록 | 정차 오차, 호출 대기 시간, 유턴 대기, 막힘 사건을 `/tmp/shuttle/shuttle_log_*.jsonl` 로 저장 |
| 패널 | 비상정지/해제 버튼(스페이스바), 불 켜진 버튼 다시 눌러 취소, 유턴 대기·막힘 경고 띠 |

## 파일

```
v5/
├─ shuttle_v5.py          ROS 노드 (플래닝 시뮬레이터 / CARLA)
├─ run_v5.sh              판단 노드만 컨테이너에 복사해서 실행 (v4 shuttle_carla_run.sh 와 같은 방식)
├─ run_all.sh             성주 안전 감시(통합판) + 판단 + 패널 한 번에
├─ frozen_up.sh           동결 판 CARLA + Autoware 띄우기 (규민 run_frozen.sh 에서 구간 달리기만 뺌)
├─ control/
│   ├─ safety_supervisor.py  성주 v2 안전 감시 + 판단 연결 ([통합] 표시)
│   └─ README.md             성주에게: 바꾼 것과 까닭
├─ INTERFACE.md           판단 ↔ 제어 토픽 약속, 성주 쪽에서 바꿀 것
├─ sim_panel.py           가짜 시뮬레이터 + 같은 버튼 패널 (ROS 필요 없음)
├─ shuttle_panel.html     버튼 패널 (노드·가짜 시뮬레이터 공용)
├─ shuttle/
│   ├─ core.py            판단 로직 (상태머신, 호출, 문, 비상정지, 막힘 감지, 유턴 판단)
│   ├─ stops.py           노선 파일 읽기
│   ├─ backend_ros.py     Autoware AD API
│   ├─ backend_mock.py    가짜 Autoware (고장 넣기 가능)
│   ├─ sim.py             가짜 시뮬레이터 묶음 (control=True 면 안전 감시도 같이)
│   ├─ control_loop.py    가짜 시뮬레이터 안에서 성주 안전 감시 돌리기
│   ├─ fleet.py           2대 운행 (배차, 승강장 양보)
│   ├─ panel.py           웹 패널 서버 + 터미널 입력
│   └─ carla_overlay.py   CARLA 화면 글자
├─ config/
│   ├─ routes/            규민 handoff4 circulation_v33k_r1_sprinter.yaml, shuttle_platforms_v33k_r1_sprinter.yaml
│   ├─ routes/circulation_v33zb_reverse_sprinter.yaml  반대 방향 후보 (tools/make_reverse_route.py, 4,020 m)
│   ├─ routes/old_v33d/   옛 판 노선·유턴
│   ├─ uturns_v33zb.yaml  지도에서 뽑은 유턴 (도서관 모서리 하나, tools/extract_uturns.py)
│   └─ park.yaml          대기 칸 (지금은 비어 있음)
├─ tests/                시험 54개 (test_scenarios.py, test_fleet.py, test_integration.py)
├─ experiments/compare_policies.py, results/   운행 방식 비교
└─ tools/  check_autoware.sh (안 움직일 때 점검), lanelet_route.py (지도만으로 정류장 사이 경로 길이),
           fake_control.py (성주 제어 노드 대신 시험)
```

## 유턴 판단 규칙

| 유턴 자리(가운데 반경 10 m) 둘레 물체 | 판단 |
|---|---|
| 움직이는 물체가 유턴 자리 안에 있거나 그쪽으로 다가옴 (맞은편 차·셔틀, 지나가는 자전거) | **기다림** |
| 뒤에서 같은 방향으로 따라오는 차 | 돎 (줄 선 차) |
| 유턴 자리의 사람·자전거·오토바이 | 15초까지 기다림. 그 뒤로도 안 움직이면 길가에 서 있다고 보고 돎 |
| 유턴 자리에 막 선 차 | 10초까지 기다림. 그 뒤는 주차로 보고 돎 (처음부터 서 있던 차는 바로 돎) |
| 종류 모르는 서 있는 물체 (콘·기둥·건물 점) | 3초 뒤 무시하고 돎 |
| 유턴 자리 밖에 서 있는 것 | 상관없이 돎 |
| 60초 넘게 기다렸는데 남은 게 서 있는 것뿐 | 돎. 움직이는 게 계속 있으면 기다리고 패널에 "원격 확인" |

물체 종류는 인지 결과의 label 을 씀. 카메라·GT 인지면 종류가 오고, LiDAR 클러스터링만 쓰면 전부 "종류 모름"이라
움직임만 보고 판단함. 돌다가 실제로 앞을 막으면 Autoware 장애물 정지가 따로 세움.

## 2대 운행 (반대 방향)

> 12/14 결정: 반대 방향이 실제로 되면(규민 차체 검사 + CARLA 주행 확인) 2대 반대 방향, 안 되면 **차 1대**로 감. 확인 전까지 실행 기본은 1대.

- 동결 판(v3.3zb) 반대 방향 순서: 정문 안쪽(같은 쪽 승강장) → 개성재 → 도서관 북문 → 도서관 남문(이쪽) → 후문(북서행) → 양성재(건너편) → 정문, 약 4,020 m
  - 캠퍼스 안에서 정문 안쪽 남동쪽 승강장(main_gate_inner_se)으로 들어갈 길이 없음(정문 밖에서 들어올 때만). 그래서 정문은 정방향과 같은 승강장을 씀
  - 후문 섬 유턴이 막혀 v3.3d 판(약 3,500 m)보다 김
- 지도만으로 경로가 이어지는지 확인함 (`tools/lanelet_route.py`, 4차로 구간 차선 바꾸기 포함). **차체 검사·CARLA 주행은 아직** → 맵 담당 확인 필요
- 개성재·도서관 북문은 승강장이 한 곳이라 두 셔틀이 같은 자리에 섬 → 먼저 선 셔틀이 떠날 때까지 30 m 앞에서 기다림. 놀고 있는 셔틀이 자리를 차지하면 다음 정류장으로 비켜 줌
- 2대가 한곳에 몰리지 않게 대기는 둘 다 "제자리"
- 실제 실행: 셔틀 노드 두 개 (`SHUTTLE_DIRECTION=reverse SHUTTLE_UI_PORT=8766` 로 하나 더). 다만 **Autoware 를 2벌 띄워야 해서** 노트북 한 대로는 어려움 (아래 판단 필요)

## 실행

### CARLA·Autoware 없이 (노트북 아무 데서나)
```bash
cd 찬일2/v5
python3 sim_panel.py                     # 브라우저 http://localhost:8765, 기본 5배속
python3 sim_panel.py --operation circulate --speed 20
python3 sim_panel.py --fleet opposite        # 2대: A 패널 :8765, B 패널 :8766
python3 sim_panel.py --control               # 성주 안전 감시(통합판)도 같이 (정류장 감속·유턴 정지 요청이 제어 쪽 코드로)
python3 -m pytest -q tests               # 시험 54개 (10초 안에 끝남)
python3 experiments/compare_policies.py  # 운행 방식 비교 -> experiments/results/
python3 experiments/compare_fleet.py     # 1대 / 2대 같은 방향 / 2대 반대 방향
```
필요한 것: 파이썬 3, PyYAML (시험은 pytest, 그림은 matplotlib).
패널 오른쪽 "가짜 시뮬레이터" 칸에서 배속과 고장(맞은편 차, 앞 막힘, 자율주행 풀림, 경로 사라짐, 출발 실패)을 넣을 수 있음.

### CARLA 위 Autoware (동결 판)
```bash
# 처음 한 번: 규민 인계 설치 (handoff4 docs/handoff/README.md)
cp -r 규민/handoff2/. ~/campus_mobility_sim/ && cp -r 규민/handoff3/. ~/campus_mobility_sim/ && cp -r 규민/handoff4/. ~/campus_mobility_sim/

bash 찬일2/v5/frozen_up.sh            # 터미널 A: CARLA + Autoware(동결 판·스프린터), "준비 끝"까지
bash 찬일2/v5/run_all.sh              # 터미널 B: 성주 안전 감시(통합판) + 판단 노드 + 패널
```
- `frozen_up.sh` 고를 것: `PERCEPTION=gt`(기본, 정답 객체) / `clustering`(동결 판과 같은 LiDAR), `WORLD=1`(레이어까지 다시 올림), `RVIZ=0`
- 판단만: `bash run_v5.sh` (성주 원본 v2 를 따로 띄워도 `/safety_supervisor/status` 글자를 읽어 정지 이유로 씀)
- 옛 판·프리우스: `bash v4/demo_up.sh` + `SHUTTLE_MAP=v33d SHUTTLE_VEHICLE=prius bash v5/run_v5.sh`
### 플래닝 시뮬레이터
```bash
SHUTTLE_CARLA_DRAW=0 CT=<Autoware 컨테이너 이름> bash 찬일2/v5/run_v5.sh
```
RViz 에 `/shuttle/markers` 를 추가하면 정류장·유턴 확인 반경이 보임.

### 환경 변수
| 이름 | 기본 | 뜻 |
|---|---|---|
| `SHUTTLE_MAP` | v33zb | `v33d` 면 옛 판 노선 (프리우스는 이때만) |
| `SHUTTLE_VEHICLE` | sprinter | `prius` 면 프리우스 노선 파일 (`SHUTTLE_MAP=v33d` 일 때) |
| `SHUTTLE_NEAR_GOAL_M` / `_SEC` | 7 / 6 | 목표 이만큼 안에서 이만큼 서 있으면 도착으로 처리 |
| `SHUTTLE_PLANNER_DEAD_SEC` | 3 | 경로 계획 출력이 이만큼 끊기면 멈춤 |
| `SHUTTLE_ROUTE_CHANGE_MIN_SEC` | 4 | 경로 변경 사이 최소 간격 |
| `SHUTTLE_TRAJ_TOPICS` | /planning/scenario_planning/trajectory,/planning/trajectory | 계획 살아 있음을 볼 토픽 |
| `SHUTTLE_ROUTE` | | 노선 파일 경로를 직접 지정 |
| `SHUTTLE_OPERATION` | demand | `circulate` = 호출 없어도 순환 |
| `SHUTTLE_DIRECTION` | forward | `reverse` = 반대 방향 노선 (2대 운행 B) |
| `SHUTTLE_IDLE_MODE` / `SHUTTLE_IDLE_HOME` | park / 6 | 할 일 없을 때: `park`(config/park.yaml 대기 칸, 없으면 home) `home`(정류장) `stay`(제자리) |
| `SHUTTLE_DWELL_SEC` | 5 | 정차 시간 |
| `SHUTTLE_WATCHDOG` / `SHUTTLE_UTURN_GATE` | 1 / 1 | 0 이면 끔 |
| `SHUTTLE_STUCK_SEC` / `SHUTTLE_STUCK_ALERT_SEC` | 20 / 40 | 막힘 1·2단계 |
| `SHUTTLE_UTURN_APPROACH_M` / `_CHECK_R` / `_CLEAR_SEC` | 25 / 30 / 2 | 유턴 판단 |
| `SHUTTLE_OBJECTS_TOPIC` | /perception/object_recognition/objects | 유턴 판단에 쓸 물체 |
| `SHUTTLE_UI_HOST` / `SHUTTLE_UI_PORT` | 127.0.0.1 / 8765 | 휴대폰으로 누르려면 0.0.0.0 |
| `SHUTTLE_CARLA_DRAW` | 1 | 0 이면 CARLA 글자 끔 |
| `SHUTTLE_HOLD_VIA` | auto | 유턴 대기 방법: `auto`(제어가 살아 있으면 속도 0 요청, 아니면 정지 모드) / `control` / `stop` |
| `SHUTTLE_SAFETY_TOPIC` | /shuttle/safety/state | 제어 상태 토픽 |

## 상태

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> STARTING: 호출 / 도착지 / 하차벨 / 대기 장소로 / (순환 운행)
    STARTING --> MOVING: 경로 설정 + 자율주행 전환 성공
    STARTING --> HALTED: 실패
    HALTED --> STARTING: retry
    MOVING --> MOVING: 가는 길 호출 -> 목표 앞당김 / 취소 -> 목표 늘림\n유턴 앞 맞은편 차 -> 대기\n막힘 -> 경로 다시 걸기 / 경고
    MOVING --> DWELL: 도착 (요청 있음)
    MOVING --> IDLE: 도착 (대기하러 온 곳)
    DWELL --> STARTING: 문 닫힘
    DWELL --> DWELL: 문열림·호출·하차벨 = 연장
    IDLE --> DWELL: 여기서 호출 / 문열림
    MOVING --> ESTOP: 비상정지 (어느 상태에서든)
    ESTOP --> MOVING: 해제 (차 정지 + 문 닫힘)
```

## 운행 방식 비교 결과 (가짜 시뮬레이터, 스프린터 노선, 1시간 x 5회)

![비교](experiments/results/compare.png)

(12/14 동결 판 노선 3,430 m 로 다시 돌림)
- 아침(시간당 90명 가정)은 **정원 12명이 막음**. 평균 대기 약 22분, 1시간 안에 95%만 처리. 차 1대로는 시간당 60명 정도까지
- 손님이 있을 때는 운행 방식 차이가 거의 없음
- 한산할 때: 계속 순환이 대기 7.1분으로 가장 짧지만 주행 거리가 15.7 km 로 가장 김. 제자리 대기는 7.4분·11.9 km.
- 수요 숫자는 가정임. 표와 가정은 `experiments/results/summary.md`.

### 차 대수·방향 비교

![2대 비교](experiments/results/fleet_compare.png)

(12/14 동결 판. 반대 방향 노선이 4,020 m 로 길어짐)
- 2대면 아침 대기가 22분 → 5~9분. 정원 문제가 풀림
- 아침: 같은 방향 대기 5.2분·탑승 9.1분, 반대 방향 대기 8.6분·탑승 6.3분 → 합은 14.4 / 14.9분으로 거의 같음
- 평시 합 12.7 / 12.3분, 한산 12.2 / 10.7분 → 손님이 적을수록 반대 방향이 나음 (가까운 방향을 골라 탐)
- 반대 방향은 개성재·도서관 북문·정문에서 승강장을 나눠 써서 양보 대기가 늘어남 (아침 2.8회/시간)
- 표: `experiments/results/fleet_summary.md`

## CARLA 에서 확인해야 할 것 (가짜 시뮬레이터로는 못 봄)

1. **유턴 대기 방법**: run_all.sh 면 안전 감시에 속도 0 요청 → 서면 게이트 비상정지로 붙잡음. 유턴 25 m 앞에서 부드럽게 서는지, 풀 때 게이트 해제 후 다시 출발하는지 (판단만 띄우면 예전처럼 정지 모드)
2. **유턴 판단 물체**: `/perception/object_recognition/objects` 에 맞은편 차가 제때 나오는지. 스프린터 미러가 객체로 잡히는 문제(규민 v33c_readme)는 자기 차 4 m 안 물체를 빼서 막음 -> 실제로 막히는지
3. **막힘 감지 숫자**: 횡단보도 보행자 양보처럼 정상적으로 서는 시간이 20초를 넘는지 (넘으면 STUCK_SEC 를 올림)
4. **도서관 모서리 유턴 판정**: 들어가는 점과 나오는 점이 10 m 거리라 "들어감" 판정(3 m)이 맞게 잡히는지
5. **정차 오차**: 기록의 `stop_err_m` (가짜는 0). 스프린터 문 위치 기준으로 1 m 안인지
6. **출발 지연**: 경로 설정 + 전환에 실제 몇 초 걸리는지 -> `experiments` 의 `start_delay` 에 반영
7. 반대 방향 노선: 차체가 레인렛 안에 드는지 (맵 담당 차체 검사). 정문 안쪽 북서쪽 승강장에서 개성재로 가는 길(636 m)이 실제로 어떻게 도는지
8. **구간 경유점**: 양성재 → 후문을 T자 삼거리로 가는지, 경유점을 지난 뒤 경로를 다시 걸 때 되돌아가지 않는지 (기록 `pass_via_point`)
9. **목표 앞 정지**: 4.5~6 m 앞 정지 쌍에서 `arrive_near` 로 6초 뒤 문이 열리는지. 그 자리가 승강장으로 괜찮은지
10. **계획 죽음 감지 토픽**: 1.9.0 컨테이너에서 `/planning/scenario_planning/trajectory` 가 맞는지 (`ros2 topic hz`). 못 받으면 감지를 안 함(경고 없이)
11. **안전 감시 + Autoware 감속이 겹칠 때**: 정류장 접근 8 km/h 와 성주 접근 곡선이 같이 걸려 너무 일찍 기어가지 않는지

## 아직 안 한 것
- 2대 운행의 패널 하나로 합치기 (지금은 셔틀마다 패널), 실제 Autoware 2대
- 구간 속도 제한(정문·횡단보도 앞 서행)은 지도 `speed_limit` 태그 쪽이라 맵 담당과 상의
