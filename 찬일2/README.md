# 찬일 / 셔틀 호출·운행 로직

담당: 경로계획, 판단

충북대 캠퍼스 자율주행 셔틀 프로젝트(speedwagon)의 셔틀 호출·운행 로직. Autoware AD API만 사용하므로 플래닝 시뮬레이터와 CARLA 위 Autoware 에서 같이 돈다 (ROS 2, rclpy).

**최신은 `v5/`** (12/16 최종 판): 규민 동결 지도(v3.3zb) + 성주 안전 감시 v3_1216 통합, 최단 경로, 문 여닫는 2초, 대기 장소 정문, 하차벨 정리. 설명과 날짜별 변경 과정은 `v5/README.md` ("변경 과정").

```bash
# CARLA·Autoware 없이 해 보기
cd 찬일2/v5 && python3 sim_panel.py --control      # 브라우저 http://localhost:8765
# CARLA 위
bash 찬일2/v5/frozen_up.sh      # 터미널 A
bash 찬일2/v5/run_all.sh        # 터미널 B
```

## 파일

| 폴더 | 파일 | 맵 | 운행 방식 |
|---|---|---|---|
| `v2/` | `shuttle_v2_stopbutton.py` | Autoware 샘플 맵 (sample-map-planning) | 출발지 → 도착지 호출, 정류장 정차 + 정차 버튼 |
| `v3/` | `shuttle_v2_loop6.py` | 팀 맵 `OpenDriveMap_v33d_loop` (순환 노선 v3.3d) | 순환 노선 + 정류장 호출 버튼 + 차 안 도착지 버튼 (중간발표 시연 버전) |
| `v3/` | `shuttle_v2_loop7.py` | 위와 같음 | loop6 + 도착지 미입력 시 문 닫고 제자리 대기 |
| `v4/` | `shuttle_v2_loop8.py` | 위와 같음 (정류장 6개) | loop7 + 버튼 GUI, 비상정지, 버튼 취소, 하차벨, 대기 장소 |
| `v4/` | `run_loop8.sh` | | loop8 실행 스크립트 (초기 위치 → GUI 라이브러리 → 실행) |
| `v5/` | `shuttle_v5.py`, `run_all.sh`, `frozen_up.sh`, `sim_panel.py` | 동결 판 v3.3zb (승강장 v33k, 스프린터). 옛 v3.3d 도 됨 | loop8 두 판 합침 + 막힘 감지 + 유턴 판단 + 목표 앞 정지·계획 죽음 처리 + 성주 안전 감시 통합 + 가짜 시뮬레이터·시험·운행 방식 비교 + CARLA 자동 시연 + 관제 콘솔 패널 (**최신**, `v5/README.md`) |

판 흐름: v2(11/9, 샘플 맵 호출) → v3 loop6·7(11/10~11, 팀 맵 순환, 중간발표) → v4 loop8(11/15, 버튼 창·비상정지·하차벨) → v5(11/21~12/16, 판단 분리·동결 지도·성주 통합·CARLA 검증). 날짜별 자세한 변경은 `v5/README.md` "변경 과정".

---

## v4: 버튼 GUI 셔틀 (`v4/shuttle_v2_loop8.py`)

![loop8 버튼 패널](v4/img/loop8_ui.png)

*Autoware Planning Simulator 에서 loop8 을 실행한 화면 (11/15). 이 캡처 뒤에 정류장 호출 버튼이 ▲▼ 방향 버튼으로 바뀌었고, 하차벨이 정류장 버튼과 따로 동작하게 바뀌었다.*

### loop7 에서 바뀐 것

- **정류장 6개**: 1 정문 → 2 양성재 → 3 후문 → 4 도서관남문 → 5 도서관북문 → **6 개성재** → 1 …
  좌표와 구간 거리는 `규민/handoff3/map/data/routes/circulation_v33d_r1.yaml` 에서 가져왔다.
- **버튼 GUI** (tkinter): 터미널에 글자를 치는 대신 버튼 창에서 누른다. 터미널 입력도 그대로 된다.
- **비상정지**: 어느 상태에서든 바로 정지 모드로 바꾸고, 출발 준비 중이던 작업도 끊는다.
- **버튼 취소**: 불 켜진 버튼을 다시 누르면 취소된다.
- **하차벨 분리**: 정류장 버튼과 상관없이 바로 다음 정류장에 선다. 다시 누르면 취소.
- **▲▼ 호출 버튼**: 엘리베이터처럼 정류장마다 방향 버튼. 지금은 ▲(순환 방향)만 동작하고 ▼ 는 양방향 확장용 자리다.
- **대기 장소**: 할 일이 없으면 정해 둔 곳으로 가서 기다린다 (차선을 막지 않게).
- **도착 예상 시간**: 실제로 달린 거리(속도 적분)로 계산해 화면에 보여 준다.

### 버튼 창

| 구역 | 버튼 | 동작 |
|---|---|---|
| 위쪽 | 상태 / 속도 / 문 | 주행 중·정차·대기·비상정지, 지금 구간(지나친 정류장 → 다음 정차), 도착 예상 시간 |
| 정류장 호출 | 정류장마다 ▲ ▼ | ▲ = 호출 (불 켜짐, 도착 예상 시간 표시), 다시 누르면 취소. ▼ = 아직 동작 안 함 |
| 내릴 정류장 | 1 ~ 6 | 차 안 도착지 버튼. 다시 누르면 취소 |
| 차 안 | 하차벨 | 다음 정류장에 무조건 정차 (불 켜짐), 다시 누르면 취소. 정차 중이면 문을 더 열어 둠 |
| 차 안 | 문 열림 | 정차 중: 연장, 누르고 있는 동안 계속 열림(출발 안 함). 문 닫고 대기 중: 다시 엶. 주행 중: 안 열림 |
| 차 안 | 문 닫힘 | 정차 중이면 최소 정차 시간(`MIN_DWELL_SEC`) 뒤 바로 닫고 출발 |
| 아래쪽 | 비상정지 (스페이스바) | 즉시 정지 |
| 아래쪽 | 비상정지 해제 | 차가 완전히 서고 문이 닫혀 있을 때만. 하던 일을 이어서 함 |
| 아래쪽 | 재시도 | 경로 설정이나 자율주행 전환에 실패해 멈췄을 때 |
| 맨 아래 | 기록 | 최근 안내 8줄 |

### 터미널 입력

| 입력 | 동작 | 입력 | 동작 |
|---|---|---|---|
| `1`~`6` | 정류장 호출 (▲) | `c 1`~`c 6` | 호출 취소 |
| `d 1`~`d 6` | 차 안 도착지 | `cd 1`~`cd 6` | 도착지 취소 |
| `b` | 하차벨 (다시 `b` = 취소) | `hold` / `release` | 문 열림 누르기 / 떼기 |
| `open` / `close` | 문 열림 / 닫힘 | `e` / `resume` | 비상정지 / 해제 |
| `status` | 현황 | `retry` | 재시도 |

### 버튼 취소하면

| 상황 | 동작 |
|---|---|
| 취소한 정류장이 가는 길 중간 | 그냥 지나간다 |
| 취소한 정류장이 지금 목표이고 아직 멂 (`COMMIT_DIST_M` = 25 m 이상) | 다음 할 일까지 목표를 늘린다. 할 일이 없으면 대기 장소로 |
| 목표가 이미 가까움 (감속 중) | 서서 엘리베이터처럼 문을 한 번 열었다 닫고 다음으로 간다 |
| 지금 문 열고 서 있는 정류장 | 이미 처리된 버튼이라 취소할 게 없다 |
| 도착지를 전부 취소 | 탄 사람이 있다고 보고 문 닫고 도착지 입력을 기다린다 |
| 비상정지 중에 누른 버튼 | 기억해 뒀다가 해제한 뒤 처리 |

정류장 호출 취소는 다른 사람이 누른 호출도 지울 수 있다. 막으려면 `ALLOW_STATION_CANCEL = False`.

### 비상정지

- 누르면 `change_to_stop` 을 최대 3번 보내고, 진행 중이던 출발 작업(경로 설정, 자율주행 전환)을 끊는다.
- 비상정지 중에도 버튼은 받아 둔다. 차가 서 있으면 문 열림으로 문을 열 수 있다 (대피용).
- 해제 조건: 차가 완전히 섬 + 문 닫힘 (정차 중에 눌렀던 경우는 문이 열린 채로 정차 상태로 돌아감).
- 해제하면 눌렀을 때 하던 일(주행, 정차, 대기)을 이어서 한다.

### 할 일이 없을 때 (`IDLE_MODE`)

| 값 | 동작 |
|---|---|
| `"home"` (기본) | `IDLE_TO_PARK_SEC`(30초) 동안 호출이 없으면 대기 정류장 `IDLE_HOME`(6 개성재)으로 가서 기다린다 |
| `"park"` | 길 밖 대기 칸 `IDLE_PARK` 로 가서 기다린다. 좌표를 넣어야 쓸 수 있다 |
| `"stay"` | 그 자리에서 기다린다 (loop7 과 같음) |

- 개성재를 기본으로 둔 까닭: 다음 정류장이 정문이라 아침 수요에 가장 빨리 간다. 노선도 개성재 뒤 N14 주차장 길로 돌아 나온다.
- 대기 칸을 쓰려면 Autoware 지도에 그 자리 레인렛이 있어야 한다. 지금 지도에는 N14 주차장 통로(r1318, r1188)가 빠져 있다.
- 도착지 미입력 대기도 `AWAIT_DEST_MAX_SEC`(90초)가 지나면 대기 장소로 간다.

### 주요 설정값 (loop7 에서 더해진 것)

| 이름 | 값 | 설명 |
|---|---|---|
| `IDLE_MODE` | `"home"` | 할 일이 없을 때 (`"park"` / `"home"` / `"stay"`) |
| `IDLE_HOME` | `"6"` | home 모드 대기 정류장 |
| `IDLE_PARK` | `None` | 대기 칸 `{"name", "after", "goal": (x, y, qz, qw)}` |
| `IDLE_TO_PARK_SEC` | `30.0` | 호출이 없으면 이만큼 뒤 대기 장소로 |
| `AWAIT_DEST_MAX_SEC` | `90.0` | 도착지 미입력 대기 최대 시간 |
| `MIN_DWELL_SEC` | `2.0` | 문 닫힘 버튼을 눌러도 최소 이만큼 열어 둠 |
| `ALLOW_STATION_CANCEL` | `True` | 정류장 호출 취소 허용 |
| `COMMIT_DIST_M` | `25.0` | 목표가 이보다 가까우면 취소돼도 목표를 바꾸지 않음 |
| `EST_SPEED` | `4.2` m/s | 도착 예상 시간용 평균 속도. 제한속도를 올린 지도에서는 키운다 |

### v4 실행 방법 (도커)

Autoware 는 도커 이미지 `ghcr.io/autowarefoundation/autoware:universe-humble-1.9.0` 로 돌린다. 지도는 `~/autoware_data/maps/OpenDriveMap_v33d_loop`(컨테이너 `/home/aw/autoware_data/maps/...`).

**1. Autoware 실행 (터미널 A)**

```bash
cd ~/autoware/docker/examples/demos/planning-simulator
docker compose -f docker-compose.yaml -f ~/campus_mobility_sim/docker/planning-simulator.pin.yaml \
  run --rm --name ps_loop planning-simulator bash -c \
  'ros2 launch autoware_launch planning_simulator.launch.xml map_path:=/home/aw/autoware_data/maps/OpenDriveMap_v33d_loop vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit'
```

**2. 셔틀 실행 (터미널 B, RViz 가 뜬 뒤)**

```bash
bash ~/speedwagon_cbnu/찬일2/v4/run_loop8.sh            # 버튼 창
bash ~/speedwagon_cbnu/찬일2/v4/run_loop8.sh --no-gui   # 터미널 입력만
```

스크립트가 하는 일: 정문에 초기 위치 놓기 → 버튼 창 라이브러리(python3-tk, fonts-nanum) 설치 → loop8 을 컨테이너 `/tmp` 로 복사 → 실행.
컨테이너가 `--rm` 이라 끄면 넣은 파일과 설치한 라이브러리가 사라지므로, 켤 때마다 이 스크립트를 다시 돌린다.
초기 위치를 RViz 에서 직접 잡았으면 `NO_INIT=1 bash run_loop8.sh`.

**빠르게 시험하기 (제한속도 40 km/h 지도)**

팀 지도는 모든 차선 제한속도가 20 km/h 라 한 바퀴가 오래 걸린다. 시험용 복사본을 만들어 쓴다 (원본은 그대로).

```bash
mkdir -p ~/autoware_data/maps/OpenDriveMap_v33d_fast
cp ~/autoware_data/maps/OpenDriveMap_v33d_loop/* ~/autoware_data/maps/OpenDriveMap_v33d_fast/
sed -i 's/k="speed_limit" v="20"/k="speed_limit" v="40"/' ~/autoware_data/maps/OpenDriveMap_v33d_fast/lanelet2_map.osm
```

1번의 `map_path` 를 `.../OpenDriveMap_v33d_fast` 로 바꾸고, loop8 의 `EST_SPEED` 를 `8.0` 쯤으로 올린다. 시연 영상은 원래 지도로 찍는다.

**CARLA 연동**

loop8 은 Autoware AD API 만 쓰므로 CARLA 브리지로 띄운 컨테이너(`i1_aw`)에서도 그대로 돈다. `규민/handoff3/integration/docs/howto_campus.md` 순서로 띄운 뒤 `CT=i1_aw bash run_loop8.sh`.

### 시연 예시

```
3        # 후문 호출 (▲) → 정문 출발, 양성재 지나 후문 정차
d 5      # 탄 사람이 도서관북문 누름
b        # 하차벨 → 다음 정류장(도서관남문)에 먼저 정차
c 3      # (호출 취소 예시) 아직 멀면 목표를 다음 할 일로 늘림
e        # 비상정지 → resume 으로 해제, 하던 주행 이어 감
```

---

## v3: 순환 노선 셔틀 (`v3/shuttle_v2_loop7.py`)

### 운행 방식

- 셔틀은 **1 정문 → 2 양성재 → 3 후문 → 4 도서관남문 → 5 도서관북문 → 1 …** 한 방향으로만 돈다.
- 처음에는 호출마다 출발지에서 도착지로 따로 갔는데, 동선 낭비가 커서 순환 노선을 따라 도는 방식으로 바꿨다.
- **눌린 정류장(호출 + 도착지)에만 서고**, 나머지는 경유점으로 지나간다.
- 도착지 버튼이 남아 있으면 아직 탄 사람이 있다는 뜻이다. 그래서 센서 없이도 내릴 사람이 다 내릴 때까지 계속 간다.
- 주행 중에 가는 길 앞쪽 정류장이 새로 눌리면 멈추지 않고 목표를 그 정류장으로 앞당긴다 (`change_route_points`). 방금 지나친 정류장이면 다음 바퀴에 들른다.
- 눌린 버튼이 하나도 없으면 그 자리에서 대기한다. `IDLE_HOME`을 정하면 그 정류장으로 가서 대기한다.

### 버튼

| 입력 | 버튼 | 동작 |
|---|---|---|
| `1`~`5` | 정류장 호출 버튼 | 정류장에서 기다리는 사람이 누름 → 그 정류장에 선다 |
| `d 1`~`d 5` | 차 안 도착지 버튼 | 탄 사람이 내릴 정류장을 누름 → 그 정류장에 선다 |
| `b` | 차 안 하차벨 | 가는 길의 바로 다음 정류장에 선다 (도착지 버튼을 깜빡했을 때) |
| `hold` / `release` | 문 잡기 | 누르고 있는 동안 문이 열려 있고, 떼면 `DWELL_SEC` 뒤 출발 |
| `status` | | 현재 상태, 눌린 버튼, 문 상태 출력 |
| `retry` | | 경로 설정이나 자율주행 전환에 실패해 멈췄을 때(HALTED) 다시 시도 |

### 문 (엘리베이터처럼)

- 정류장에 서면 문이 `DWELL_SEC` 동안 열린다. 그 정류장의 호출 버튼이나 `b`를 누르면 다시 연장된다.
- 문이 닫힌 뒤 그 자리에서 대기할 때는 문을 닫아 둔다. 그 정류장 호출 버튼을 누르면 다시 열린다.

### 도착지를 안 누른 승객 (`NO_DEST_POLICY`)

호출 정류장에서 문이 열렸다가 닫힐 때까지 도착지 버튼이 하나도 안 눌린 경우의 처리 방식이다.

| 값 | 동작 |
|---|---|
| `"wait"` (loop7 기본) | 엘리베이터처럼 문을 닫고 그 자리에서 기다린다. `REMIND_SEC`(20초)마다 "내릴 정류장을 눌러 주세요"를 안내한다. 그 사이 다른 정류장 호출이 오면 그대로 출발하고, 탄 사람은 가는 중에 도착지를 누르면 된다. 아무도 안 탔으면 그대로 대기하므로 빈 차로 도는 일이 없다. |
| `"loop"` (loop6 방식) | 탄 사람이 도착지를 안 눌렀을 수 있다고 보고, 그 정류장으로 돌아올 때까지 한 바퀴 돈다. 도중에 도착지 버튼이 눌리면 이 규칙은 풀린다. |

### 상태

| 상태 | 의미 |
|---|---|
| `IDLE` | 할 일 없음, 정류장에서 대기 |
| `STARTING` | 경로 설정과 자율주행 전환 중 |
| `MOVING` | 이동 중 |
| `DWELL` | 정류장에 정차 중 (문 열림) |
| `HALTED` | 경로 설정이나 전환 실패 → `retry` |

### 정류장

| 번호 | 이름 | 다음 정류장까지 (m) |
|---|---|---|
| 1 | 정문 | 426 |
| 2 | 양성재 | 943 |
| 3 | 후문 | 605 |
| 4 | 도서관남문 | 492 |
| 5 | 도서관북문 | 539 |

좌표는 코드의 `LOCATIONS`에 있다 (`info/circulation_v33d_r1.yaml` 기준). `goal`은 정차 자리, `via`는 지나갈 때 쓰는 경유점(차선 가운데)이다. 거리(`LEG_M`)는 도착 예상 시간 안내용이다.

### 주요 설정값

| 이름 | 값 | 설명 |
|---|---|---|
| `INITIAL_KEY` | `"1"` | 시작할 때 차가 서 있는 정류장 |
| `IDLE_HOME` | `None` | 할 일이 없을 때 돌아갈 정류장 (None이면 그 자리) |
| `NO_DEST_POLICY` | `"wait"` | 도착지 미입력 승객 처리 (`"wait"` / `"loop"`) |
| `DWELL_SEC` | `3.0` | 정차 시간 (테스트용 3초) |
| `EST_SPEED` | `4.2` m/s | 도착 예상 시간 계산용 평균 속도 (약 15 km/h) |
| `PASS_RADIUS_M` | `6.0` | 경유점에서 이 거리 안을 지나가면 "지나쳤다"고 본다 |
| `MIN_STOP_DIST_M` | `10.0` | 이보다 가까운 정류장은 다음 바퀴에 처리 |
| `ENGAGE_RETRIES` | `5` | 자율주행 전환 재시도 횟수 |

### 사용하는 Autoware 인터페이스

| 종류 | 이름 |
|---|---|
| 서비스 | `/api/routing/set_route_points`, `/api/routing/change_route_points`, `/api/routing/clear_route` |
| 서비스 | `/api/operation_mode/change_to_autonomous`, `/api/operation_mode/change_to_stop` |
| 구독 | `/api/routing/state`, `/api/operation_mode/state`, `/localization/kinematic_state` |
| 발행 | `/shuttle/markers` (MarkerArray, RViz 표시) |

### RViz 표시

RViz에서 Add → By topic → `/shuttle/markers` → MarkerArray를 추가한다.

- 초록 = 지금 정차 중(문 열림)
- 파랑 = 다음 정차 / 문 닫고 대기 중
- 노랑 = 눌린 정류장 (WAITING = 호출, GET OFF = 내릴 사람)
- 어두운 회색 = 이번 구간에서 이미 지남
- 회색 = 요청 없음

### 실행 방법

**1. 시뮬레이터 실행 (터미널 A)**

```bash
source ~/autoware/install/setup.bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=$HOME/autoware_map/OpenDriveMap_v33d_loop \
  vehicle_model:=sample_vehicle \
  sensor_model:=sample_sensor_kit
```

`map_path`는 각자 맵을 둔 위치로 바꾼다. `~` 대신 `$HOME`을 써야 한다.

**2. 초기 위치 설정**

RViz의 2D Pose Estimate(P 키)로 차량을 **정문(1번) 정류장 안쪽 차선 위**에 올리고, 드래그해서 차선 방향과 맞춘다 (`INITIAL_KEY = "1"`).

**3. 셔틀 노드 실행 (터미널 B)**

```bash
source ~/autoware/install/setup.bash
python3 v3/shuttle_v2_loop7.py
```

conda 같은 가상환경이 켜져 있으면 ROS 파이썬 패키지를 못 찾을 수 있으니 시스템 파이썬으로 실행한다.

### 시연 예시

```
1        # 정문에서 호출 → 정문에서 문 열림
d 3      # 탄 사람이 후문 누름 → 양성재는 지나가고 후문에 정차
4        # 주행 중 도서관남문 호출 → 후문 다음에 도서관남문 정차
```

---

## v2: 호출 + 정차 버튼 (`v2/shuttle_v2_stopbutton.py`)

샘플 맵 위에서 `출발지 도착지`로 호출하는 버전이다.

### 운행 방식

```
호출(출발지 도착지) → 출발지로 이동 → 정차 10초(탑승) → 도착지로 이동 → 정차 10초(하차) → 다음 호출
```

- 운행 중에 들어온 호출은 대기열(FIFO)에 쌓였다가 순서대로 처리한다.
- 정류장은 `LANE_ORDER`(1→2→3→4→5) 순서로 길 위에 놓여 있다고 보고, 반대 방향도 같은 정류장을 역순으로 지나갈 수 있다고 가정한다.

### 정차 버튼 (버스 하차벨과 비슷하게)

- **주행 중에 누르면** 가는 길에 있는 다음 정류장에 10초 정차했다가 원래 목적지로 계속 간다.
  - 예) 1 → 3 이동 중 2 이전에 누르면 2에서 정차, 2를 지난 뒤에 누르면 3(원래 정차 예정)
  - 정류장이 너무 가까워 설 수 없으면(`MIN_STOP_DIST_M` = 10 m) 그다음 정류장에 정차한다.
- **정차 중에 누르면** 남은 정차 시간이 다시 10초로 늘어난다.
- **누르고 있는 동안**(`hold` ~ `release`)은 출발하지 않고, 떼면 10초 뒤에 출발한다.
- 아무도 안 누르면 정차 10초 뒤 알아서 다음 호출로 출발한다.

### 입력

| 입력 | 동작 |
|---|---|
| `1 5` | 호출 (출발지 도착지) |
| `b` | 정차 버튼 |
| `hold` / `release` | 정차 버튼 누르기 / 떼기 |
| `status` | 현재 상태 출력 |
| `retry` | 목표 전송이나 자율주행 전환 실패 시 다시 시도 |

### 상태

`IDLE`(대기) / `STARTING`(목표 전송·자율주행 전환 중) / `MOVING`(이동 중) / `DWELL`(정차 중: 탑승·하차·정차 요청) / `HALTED`(실패해 멈춤 → `retry`)

### 지점

| 번호 | 이름 |
|---|---|
| 1 | 정문 |
| 2 | 기타 |
| 3 | 남문 |
| 4 | 중앙 |
| 5 | 동문 |

좌표는 Autoware 샘플 맵(sample-map-planning) 기준이고 코드의 `LOCATIONS`에 있다. 샘플 맵은 차선이 방향별로 하나라서 반대 방향 호출은 큰 루프를 돌아 간다.

### 실행 방법

```bash
# 터미널 A
source ~/autoware/install/setup.bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=$HOME/autoware_map/sample-map-planning \
  vehicle_model:=sample_vehicle \
  sensor_model:=sample_sensor_kit

# RViz에서 2D Pose Estimate로 차량을 차선 위에 올린 뒤

# 터미널 B
source ~/autoware/install/setup.bash
python3 v2/shuttle_v2_stopbutton.py
```

v2는 목표를 `/planning/mission_planning/goal` 토픽으로 보내고, 위치는 `/localization/pose_twist_fusion_filter/pose_with_covariance`에서 받는다.

---

## 문제 해결

| 증상 | 확인할 것 |
|---|---|
| 자율주행 모드 전환 실패: `The target mode is not available` | 궤적이 나오는지 `ros2 topic hz /planning/scenario_planning/trajectory`로, 전환 가능 여부는 `ros2 topic echo /api/operation_mode/state --once`(`is_autonomous_mode_available`)로 확인한다. 노트북 부하가 크면 RViz의 PointCloud Map 표시를 끈다. 멈췄으면 `retry`. |
| 서비스를 찾을 수 없음 | 셔틀 노드 터미널에서 `source ~/autoware/install/setup.bash`를 했는지, 시뮬레이터가 완전히 뜬 뒤인지 확인한다. |
| 경로가 설정되지 않음 | 초기 위치가 차선 위인지, 방향이 차선 방향과 맞는지 확인한다. 경로 상태는 `ros2 topic echo /api/routing/state`로 본다. |
| 맵이 안 뜸 | `map_path`에 `~`를 썼는지 확인한다. |
| (v4) 버튼 창이 안 뜸 | 컨테이너에 `python3-tk` 가 있는지, 호스트에서 `xhost +local:` 을 했는지 본다. 안 되면 `--no-gui`. |
| (v4) 버튼 창 한글이 네모 | 컨테이너에 `fonts-nanum` 을 설치한다 (`run_loop8.sh` 가 함께 설치). |
| (v4) `docker cp` 에서 `no such directory` | `docker ps` 에 `ps_loop` 가 있는지 본다. 없으면 Autoware(터미널 A)부터 다시 띄운다. |
| (v4) `ros2: command not found` | 호스트에는 Autoware 가 없다. 명령은 `docker exec ... ps_loop` 로 컨테이너 안에서 돌린다. |

## 향후 계획

v5 에서 한 것: 순환/호출 운행 비교 실험, 2대 반대 방향(▼ 버튼) 가짜 시뮬레이터, 정지 이유 구분(장애물 앞 정지는 성주 안전 감시).

- CARLA 위에서 v5 (`frozen_up.sh` → `run_all.sh`) 실제 주행 확인 (`v5/README.md` "CARLA 에서 확인할 것")
- 2대 운행: 반대 방향 노선 차체 검사·CARLA 확인 뒤 결정 (안 되면 1대)
- 대기 칸: 지도에 주차 구역이 생기면 `IDLE_MODE = "park"` (후진 주차는 Autoware 주차 모드)
- CARLA 시연 영상

## 변경 이력

- v1: 출발지 → 도착지 호출, FIFO 대기열 (샘플 맵, 정차 없음)
- v2: 정류장 정차 10초, 정차 버튼(b / hold / release), 자율주행 전환 재시도와 `retry`
- v3 loop6: 팀 맵(v3.3d 순환 노선)으로 전환, 순환 운행 + 정류장 호출 버튼 + 차 안 도착지 버튼, 주행 중 목표 앞당기기, RViz 마커 (중간발표 시연)
- v3 loop7: 도착지 미입력 시 한 바퀴 대신 문 닫고 제자리 대기 (`NO_DEST_POLICY`)
- v4 loop8: 정류장 6개(개성재), 버튼 GUI, 비상정지, 버튼 취소(취소돼도 이미 서면 문 한 번 열었다 닫음), 하차벨 분리(취소 가능), ▲▼ 호출 버튼, 대기 장소(`IDLE_MODE`), 실제 달린 거리로 도착 예상 시간, 도커 실행 스크립트
- v5 (11/21~12/14): loop8 두 판 합침, 판단 로직 분리(ROS 없이 시험), 웹 패널, 막힘 감지, 유턴 판단, 2대 운행 후보, 스프린터 기본, 동결 지도(v3.3zb)·구간 경유점, 목표 앞 정지 = 도착, 계획 죽음 감지, 성주 v2 안전 감시 통합. 자세한 것은 `v5/README.md`
