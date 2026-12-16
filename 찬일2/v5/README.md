# v5: 셔틀 판단 (동결 지도 + 성주 안전 감시 통합)

담당: 찬일 (경로 계획·판단). 2026-12-15 판.

충북대 캠퍼스 자율주행 셔틀의 판단 노드. 어느 정류장으로 갈지 정하고, Autoware 에 경로를 걸고, 버튼·문·비상정지를 처리하고,
막힘·유턴·도착 이상을 판단한다. Autoware AD API 만 쓰므로 플래닝 시뮬레이터와 CARLA 위 Autoware 에서 같은 코드로 돈다.
판단 로직(`shuttle/core.py`)은 ROS 를 몰라서 CARLA·Autoware 없이 가짜 시뮬레이터로 시험할 수 있다.


## 12/16 하차벨: 정류장에서 문이 열리면 꺼짐

- 버스처럼 정류장에서 문이 열리면 어떤 이유든(도착, 출발 직전 다시 열기, 출발 실패 뒤 열기, 대기 중 열기) 하차벨을 끈다.
  예전에는 출발 직전 하차벨(다음 정류장) → 같은 정류장에서 문 다시 열림이면 하차벨이 남아 다음 정류장에 한 번 더 섰음.
  기록 `bell_cleared`, 안내 "여기서 문이 열려 하차벨을 껐습니다".
- 출발 실패로 정류장에 멈춰 있을 때 하차벨 = 여기서 문 열기(문 열림 버튼과 같음). 길 가운데서 멈췄으면 다음 정류장 정차로 켜짐 (예전엔 "처리할 수 없음").
- 비상정지 중 대피용 문 열림은 정류장이 아니라서 하차벨을 끄지 않음.
- 시험 2개 추가(72개 통과).

## 12/16 문 열리고 닫히는 시간 (찬일)
- `DOOR_MOVE_SEC = 2.0` (shuttle/core.py Params): 도착하면 2초 동안 열리고, 다 열린 뒤 정차 시간(5초)을 셈, 끝나면 2초 동안 닫히고 다 닫힌 뒤에야 출발
- 닫히는 중에 **문 열림·같은 정류장 호출·하차벨**을 누르면 엘리베이터처럼 다시 열림 (닫힌 만큼만 다시 열리는 데 걸림, 기록 이벤트 `door_reverse`)
- 정차 한 번에 약 4초 늘어남 -> 도착 예상 시간 계산에도 넣음. 비상정지 중 대피용 문은 지금처럼 바로 열고 닫힘
- 패널: 문 칸에 열리는 중·열림·닫히는 중·닫힘, 문 그림이 2초 동안 움직임
- 예전처럼 바로 열고 닫기: Params(DOOR_MOVE_SEC=0)
- 시험 4개 추가(69개 통과). 가짜 4시간 운행(최단 경로·순환 각각): 멈춤 0, 닫히는 중 다시 열림 10~12회 정상

## 12/16 통합: 성주 v3_1216 + 규민 문서 (찬일 정리)
- **판단(shuttle/core.py)**: 성주 수정 합침 (찬일 12/15 오후 수정과 충돌 없음)
  - 최단 경로 운행: `run_v5.sh` 가 기본으로 `SHUTTLE_DIRECT_LEGS=all` -> 구간마다 Autoware 최단 경로, 시험으로 찾은 예외만 경유 정류장(`DIRECT_ON`)·경유 좌표(`DIRECT_XY`). 예전 순환 노선으로: `SHUTTLE_DIRECT_LEGS=none bash run_all.sh`
  - 시작 위치: 판단 노드가 다시 뜨면 차 위치 15 m 안 정류장을 출발 정류장으로 잡음 (예전엔 늘 정문이라고 가정)
  - 유턴 대기: 클러스터링 물체 ID 가 바뀌어도 서 있던 시간 이어받기, 0.5초 넘게 보일 때만 유턴 대기, 유턴 들어감 판정 6 m
- **안전 감시(control/safety_supervisor.py)**: 성주 패치 9개 합침 (찬일 앞차 따라가기·km/h 입력 그대로)
  - 접촉 잠금: 움직이며 0.5 m 안 접근 또는 범퍼 앞에서 물체가 사라지면 운영자가 풀 때까지 정지. 풀기: `docker exec i1_aw bash -lc 'source /opt/autoware/setup.bash; ros2 topic pub -1 /safety_supervisor/cmd std_msgs/msg/String "{data: clear}"'`
  - 클러스터링 UNKNOWN 물체 속도 직접 추정, 카메라(YOLOv8)-라이다 연결, 보행자 양보 정지(7.5 m), HOLD 풀림 고침, 필요 감속도 기준 제동
- **Autoware 설정(frozen_up.sh 기본)**: `config/autoware/v5_sprinter_cw.override.yaml` = 규민 스프린터 설정 + 횡단보도·차선변경이 UNKNOWN 물체를 안 보게 (`target_object.unknown: false`). 성주가 찾은 원인: 1.9.0 횡단보도 모듈이 UNKNOWN 물체에서 무한 재귀(양성재 출발 멈춤), 유턴 전 차선 변경이 길가 UNKNOWN 으로 막힘. 예전 설정으로: `VEH_COMPOSE=~/campus_mobility_sim/integration/config/s90e_sprinter_brmap.override.yaml bash frozen_up.sh`
- **frozen_up.sh**: `TOUR=1` (또는 16) = 규민 발표 꾸밈 판(사진 외벽·꾸밈 957개) 월드. 주행 성능 확인 전
- **성주 도구 `tools/sj/`**: cam_yolo.py(카메라+YOLOv8, 가상환경 ~/sj/venv-cam), campus_life.py(교내 차량·학생), campus_labels.py(건물 이름표), teleport_ego.py(셔틀 옮기기 X Y YAW), route_dryrun.py·path_show.py(지도로 최단 경로 계산), objwatch.py
- 성주가 알린 Autoware 문제: 고리 모양 경로(캠퍼스 한 바퀴, 출발 차선으로 되돌아오는 경로)를 보내면 mission_planner 무한 반복 -> 이후 경로 요청 응답 없음 -> Autoware 재시작. `demo_down.sh keep-carla` 로 Autoware 만 내리면 CARLA 가 멈출 수 있음 -> CARLA 까지 다시 띄우기
- 규민: 문서 정리만(12/15 19:49), v5 에 넣을 코드 없음
- 반대 방향(run_reverse.sh)은 발표 뒤로 미룸 (12/16 zip 에서 뺌)

## 지금 상태

| | |
|---|---|
| 확인됨 | 가짜 시뮬레이터 시험 64개 통과 (판단 단독 + 성주 안전 감시와 같이). 가짜 6시간 무작위 운행(호출·버튼·비상정지·고장 섞음) 여러 번: 멈춤·꼬임 없음, 주행 중 문 열림 0번, 정차 오차 평균 0.1 m |
| CARLA | **12/15 아침 CARLA·Autoware 자동 시연(`tools/auto_demo.py`) 14장면 중 12 통과.** 정차 오차 0.42~0.48 m. 실패 2개(4a, 5a)는 아래 "알려진 문제" |
| 아직 | 실패 장면 고친 판(12/15 오전)으로 CARLA 다시 돌리기, 실제 장애물 장면, 2대 운행 |
| 지도 | 규민 동결 판(11/27): 도로망 v3.26, Lanelet2 v3.3zb, 승강장 v33k, 스프린터 |
| 제어 | 성주 v2(12/13) 안전 감시를 판단과 붙인 통합판 `control/safety_supervisor.py` |

> **속도 단위:** 사람이 보고 넣는 곳(버튼 패널, 장면 패널, `carla_oncoming.py --speed`, 안전 감시 `inject cross/walk` 속도)은 모두 **km/h**. 코드 안쪽과 CARLA·Autoware 는 m/s 라 넣을 때 3.6 으로 나눠 바꿈.


### 반대 방향 한 바퀴 (12/15, 정방향과 따로)
- **12/16 반대 방향은 최단 경로 예외를 끔**: 성주 `DIRECT_ON`·`DIRECT_XY`는 정방향 구간(3-2, 2-1 등) 기준이라 반대 방향에 쓰면 도서관 남문·정방향 경유점을 거쳐 돎. `SHUTTLE_DIRECTION=reverse`면 `DIRECT_LEGS=none`(노선 파일 경로 그대로). 일부러 켜려면 `SHUTTLE_REVERSE_DIRECT=1`. 정방향은 그대로
- **12/16 CARLA 없이 확인 (노트북)**: `bash tools/psim_reverse.sh` -> Autoware 플래닝 시뮬레이터(동결 지도 v3.3zb, 스프린터 차체) + 판단(반대 방향) + `reverse_lap.py` 한 바퀴. 구간마다 경로가 나오는지·반대 차로·후문 고리를 따라가는지 확인. CARLA 차 움직임·인지·정차 오차는 못 봄. 결과 `~/reverse_lap_<시각>/result.txt`, 로그 `~/psim_reverse_logs/`
- **12/16 zip·GitHub 판에는 `tools/run_reverse.sh`, `tools/reverse_lap.py` 가 없음** (발표 뒤로 미룸). 노선 파일과 `SHUTTLE_DIRECTION=reverse` 옵션만 들어 있고, 기본 실행은 정방향. CARLA 한 바퀴 완주는 아직 확인 안 됨
- 한 번에: `bash ~/speedwagon_cbnu/찬일2/v5/tools/run_reverse.sh` -> CARLA·Autoware 가 떠 있으면 그대로 쓰고, 없으면 켬 -> 판단을 반대 방향(`SHUTTLE_DIRECTION=reverse`)으로 띄움 -> `tools/reverse_lap.py` 가 정류장 호출을 순서대로 누르며 한 바퀴(정문 -> 개성재 -> 도서관 북문 -> 도서관 남문 -> 후문 -> 양성재 -> 정문, 3,941 m) -> 녹화·기록 -> 끔(`KEEP=1` 이면 안 끔)
- 결과: `~/reverse_lap_<시각>/` (demo.mp4, result.txt 구간별 시간·정차 오차, summary.md)
- 정방향 버튼 패널(run_all.sh)이 떠 있으면 먼저 Ctrl+C 로 끄고 실행
- 12/15 CARLA 1차: 정문 -> 개성재 -> 북문 -> 남문 ✅ (정차 오차 0.41~0.46 m). 남문 -> 후문 ❌ "The planned route is empty": 옛 후문(안쪽 북서행) 승강장으로 가는 길이 지도에서 차 통행 금지(participant:vehicle=no, 후문 섬 유턴 막음)로 막혀 있었음. -> 후문을 정방향과 같은 후문 안쪽 동남행 승강장으로 바꿈(남문 -> 후문 393 m, 후문 -> 양성재 1,197 m, 한 바퀴 3,941 m). make_reverse_route.py 도 통행 금지 레인렛을 빼고 길을 찾게 고침. 개성재 -> 북문은 통행 금지(게이트·볼라드)를 지나 Autoware 가 다른 길로 돎(CARLA 에서 됨). 2차 CARLA 시험 남음
- 지도 확인: 6구간 모두 끊김 없음, 유턴 없이 닫힘, Autoware 가 고를 최단 길 = 노선 파일(6구간 모두). 양성재 -> 정문만 다른 길과 9 m 차이. 차선 변경 2곳 (592,726) (422,859). 후문 가는 T자 교차로 (625,475) 에서 정방향 경로와 겹침(2대 운행 시 양보 규칙 필요)

## 빠른 실행

### CARLA·Autoware 없이 (노트북 아무 데서나)
```bash
cd 찬일2/v5
python3 sim_panel.py                 # 가짜 시뮬레이터 + 버튼 패널 http://localhost:8765 (기본 5배속)
python3 sim_panel.py --control       # 성주 안전 감시도 같이 돌림
python3 experiments/demo_run.py      # 시연 장면 한 번 (호출 → 보행자 정지 → 목표 앞 정지 → 유턴 대기)
python3 -m pytest -q tests           # 시험 64개 (10초 안)
```
필요한 것: 파이썬 3 (시험은 pytest, 그림은 matplotlib). PyYAML 이 없으면 `config/` 의 `.json` 사본을 읽음 (`tools/yaml2json.py` 로 만듦).

윈도우 노트북: 압축 파일과 `run_shuttle_sim.bat` 을 같은 폴더(다운로드)에 두고 bat 실행 → 압축 풀고 `py -3 sim_panel.py --control --port 8765` 를 새 창에 띄움. 브라우저로 http://localhost:8765. 끌 때는 검은 "shuttle sim" 창 닫기.
패널 오른쪽 "가짜 시뮬레이터" 칸에서 배속과 고장(맞은편 차, 앞 막힘, 자율주행 풀림, 경로 사라짐, 출발 실패)을 넣을 수 있다.

### 설치 없이 링크로 (브라우저판)
- Claude 산출물(artifact) "SPEEDWAGON 셔틀 버튼 패널": 같은 패널 + 가짜 시뮬레이터 + 성주 안전 감시가 **브라우저 안 파이썬(Pyodide)**으로 돎. 휴대폰·다른 PC 에서 열어도 됨 (처음 열 때 약 10 MB 받음)
- 판단·안전 감시 코드를 고친 뒤 다시 만들기: `python3 tools/build_web_panel.py` → `web/dist/index.html` + `bundle.json` 을 다시 올림

### CARLA 위 Autoware (동결 판)
```bash
# 처음 한 번: 규민 인계 설치 (규민/handoff4/docs/handoff/README.md)
cp -r 규민/handoff2/. ~/campus_mobility_sim/
cp -r 규민/handoff3/. ~/campus_mobility_sim/
cp -r 규민/handoff4/. ~/campus_mobility_sim/

bash 찬일2/v5/frozen_up.sh     # 터미널 A: CARLA + Autoware(동결 판·스프린터). "준비 끝"까지 기다림
bash 찬일2/v5/run_all.sh       # 터미널 B: 성주 안전 감시(통합판) + 판단 노드 + 패널
```
- 끌 때: 터미널 B Ctrl+C, 터미널 A Ctrl+C 뒤 `bash 찬일2/v4/demo_down.sh`
- `frozen_up.sh` 고를 것: `PERCEPTION=gt`(기본, 정답 객체) / `PERCEPTION=clustering`(동결 판과 같은 LiDAR), `WORLD=1`(지면·나무·건물 레이어까지 다시 올림, 오래 걸림), `RVIZ=0`(메모리 아낄 때)
- 판단만 띄우기: `bash run_v5.sh`. 성주 원본 v2 를 따로 띄워도 판단이 `/safety_supervisor/status` 글자를 읽어 정지 이유로 씀
- 옛 지도(v3.3d)·프리우스: `bash v4/demo_up.sh` + `SHUTTLE_MAP=v33d SHUTTLE_VEHICLE=prius bash v5/run_v5.sh`

### CARLA 자동 시연 + 녹화 (사람 없이 한 번 돌리고 끄기)
```bash
nohup bash ~/speedwagon_cbnu/찬일2/v5/tools/run_once.sh > ~/run_once.log 2>&1 &
```
- CARLA·Autoware 띄움 → 판단+안전 감시 → `auto_demo.py` 가 패널 버튼을 대신 누르며 장면 1~5 → 화면 녹화 → 다 끄고 선샤인만 남김 (30분쯤, `KEEP=1` 이면 안 끔)
- 결과: `~/auto_demo_<시각>/result.txt`(장면별 ✅/❌), `demo.mkv`·`demo.mp4`(녹화), `progress.txt`, `shuttle/`(판단 기록 jsonl), `summary.md`
- 장면: 1 양성재 호출 / 2·3 도서관 북문 도착지, T자 경유점, **CARLA 에 실제로 세운 차·건너는 보행자**(`--obstacles virtual` 이면 안전 감시에만 넣는 가상 물체) / 4 유턴 앞 맞은편 차(CARLA 차가 맞은편 차로를 따라 옴) / 5 차 안 버튼(출발 직전 문열림, 가는 길 호출, 주행 중 문열림·하차벨, 비상정지, 호출 취소)
- 녹화는 X11 세션일 때 ffmpeg 로 화면 전체. **밤·새벽에 걸어 둘 때는 화면 꺼짐을 꺼 둘 것** (안 그러면 까만 화면이 녹화됨):
  `gsettings set org.gnome.desktop.session idle-delay 0; gsettings set org.gnome.desktop.screensaver lock-enabled false`
- 우분투 기본 동영상 앱이 mp4 를 못 여는 경우가 있음 ("movie could not be found"). `vlc` 나 `ffplay` 로 보면 됨. 파일은 일반 H.264 라 윈도우·휴대폰에서 그대로 열림
- 영상 줄이기(카톡 등): `ffmpeg -i demo.mp4 -vf scale=1280:-2 -crf 30 -preset veryfast -movflags +faststart demo_small.mp4`

### CARLA 에서 돌리는 도중에 장애물·보행자 넣고 빼기
```bash
~/campus_mobility_sim/.venv-carla/bin/python ~/speedwagon_cbnu/찬일2/v5/tools/carla_scene.py   # 브라우저로 http://localhost:8770
```
- CARLA·Autoware 가 떠 있는 동안 아무 때나 띄움. 자차 **앞 범퍼에서** 차로를 따라 **d m 앞**에 넣음 (거리·속도·옆 거리 입력)
- 차: 앞에 선 차 / **길가에 세운 차**(차로 오른쪽 끝에 붙임, 비켜 가기 시험용) / 맞은편 차로에 선 차 / 앞에서 천천히 가는 차 / 맞은편에서 오는 차 (움직이는 차는 차로 점을 따라감)
- 비켜 가기(우회)는 Autoware `static_obstacle_avoidance` 몫. 규민 s93: 콘은 10 km/h 에서 비켜 감, 15 km/h 에서는 obstacle_stop 으로 5.4 m 앞에 섬. 성주 안전 감시가 경로 위 물체로 보고 먼저 세울 수 있음 → CARLA 에서 "서서 기다리다 비키는 길이 나오면 가는지" 확인할 것. 차로 한가운데 선 차는 보통 비켜 가지 않고 기다림(판단: 이유 있는 정지 90초 뒤 경고). 비켜 가도 되는지·옆 여유는 운영 규칙으로 정할 것(규민 질문)
- 보행자: 오른쪽·왼쪽에서 건넘 (다 건너면 섬, "자동으로 지움"이면 5초 뒤 지움) / 차로에 서 있음
- 킥보드: CARLA 0.9.15 에 킥보드가 없어 **자전거로 대신**(인지 종류 BICYCLE, 35 m 안에서 잡음). 차로 오른쪽에 서 있음 / 앞에서 같은 방향으로 감(기본 11 km/h)
- 소품: 콘 / 상자 / 콘 3개로 차로 막기 (role_name obstacle → 정답 인지가 잡음)
- 목록에서 하나씩 빼기, 마지막 것 빼기, 전부 빼기. 패널을 끄면(Ctrl+C) 넣은 것은 다 지움
- 인지가 잡는 거리(gt_objects2): 차 35 m, 보행자 17.5 m, 소품 12.5 m. 그보다 멀리 넣으면 다가가야 반응함
- 버튼 패널 모양(12/15 C안 · 관제 콘솔): 왼쪽 지금 상태·노선, 가운데 정류장 표(줄마다 엘리베이터식 ▼ 호출 · 번호 내림 버튼) 아래 문 열림·문 닫힘·하차벨, 오른쪽 CARLA 장애물(가짜 시뮬이면 가짜 시뮬 도구), 아래 안내. [다시 시도]는 비상정지 옆, 멈췄을 때(HALTED)만 켜짐. 예전 모양은 `shuttle_panel_old.html`(되돌리려면 이 파일을 `shuttle_panel.html` 로 복사)
- 버튼 패널(:8765)에서 바로 넣고 뺄 수 있음: CARLA 로 돌 때 "CARLA 장애물·보행자" 칸에 장면 패널과 같은 버튼·거리·속도(km/h)·넣은 것 목록이 나옴. 장면 서버(`carla_scene.py`, :8770)는 떠 있어야 함(버튼 패널이 :8770 API 를 직접 부름). 따로 창으로도 열 수 있음
- 가짜 시뮬레이터에서는 버튼 패널 "가짜 시뮬레이터" 칸으로 넣음: 고장(앞 막힘·맞은편 차·자율주행 풀림·경로 사라짐·출발 실패) + 장애물(앞 범퍼에서 d m(기본 25, 패널에서 입력) 앞에 선 보행자·건너는 보행자·선 차·킥보드 서 있음·앞에 킥보드 감, 있는 시간 30초 / 2분 / 지울 때까지, 다 지우기). 가짜 차는 핸들을 못 꺾어 비켜 가기는 시험 못 함(서서 기다리기·경고만). `--control` 일 때 안전 감시가 실제로 감속·정지

### 플래닝 시뮬레이터
```bash
SHUTTLE_CARLA_DRAW=0 CT=<Autoware 컨테이너 이름> bash 찬일2/v5/run_v5.sh
```
RViz 에 `/shuttle/markers`(MarkerArray)를 추가하면 정류장·유턴 확인 반경이 보인다.

## 운행

- 노선: **1 정문 안쪽 → 2 양성재 → 3 후문 안쪽 → 4 도서관 남문 → 5 도서관 북문 → 6 개성재 → 1**, 한 바퀴 3,430.5 m (규민 `circulation_v33k_r1_sprinter.yaml`)
- 눌린 정류장(정류장 호출 + 차 안 도착지 + 하차벨)에만 서고 나머지는 경유점으로 지나감. 가는 길 앞쪽 정류장이 새로 눌리면 목표를 앞당김
- 운행 방식: `demand`(호출 있을 때만, 기본) / `circulate`(호출 없어도 계속 순환)
- 할 일이 없을 때: `park`(길 밖 대기 칸, 기본. 지금 지도엔 칸이 없어 정문으로 감. 12/16에 개성재→정문으로 바꿈: 개성재는 한 방향 1차로라 서 있으면 뒤차가 못 지나가고, 정문은 같은 방향 2차로라 옆 차로로 지나감) / `home`(정류장) / `stay`(제자리)
- 패널(웹): 정류장 ▲ 호출, 차 안 도착지 1~6, 하차벨, 문 열림·닫힘, 비상정지(스페이스바)·해제, 재시도. 불 켜진 버튼을 다시 누르면 취소
- 패널 노선도: 점선 = 정류장 순서(개략), **파란 선 = 셔틀이 실제로 달린 길**(브라우저에 노선별로 저장돼 다음 실행에도 보임). 12/15 전에는 점선만 있어서 실제 도로를 달리는 차가 노선 밖으로 벗어나 보였음
- 기록: 정차 오차, 호출 대기 시간, 유턴 대기, 막힘 사건 → `/tmp/shuttle/shuttle_log_*.jsonl`

### 동결 지도에서 달라진 것
- **구간 경유점**: 양성재 → 후문 구간은 T자 삼거리 경유점(634.7, 495.7)을 꼭 지나야 함(없으면 Autoware 가 구불길 442709221 로 감). 경로를 걸 때마다 끼우고, 이미 지난 뒤 경로를 다시 걸 때는 뺌(넣으면 되돌아감)
- **유턴**: 후문 섬 유턴은 막힘(현장 확인, 규민 s88). 남은 유턴은 도서관 모서리(lanelet 52803, 도서관 북문 다음) 하나
- 정문 → 도서관 북문 길은 왕복 4차로

## 판단 규칙

### 막힘·이상 감지 (주행 중)

| 상황 | 판단 |
|---|---|
| 정류장이 아닌데 20초 서 있음, 이유 모름 | 경로 다시 걸기. 40초면 패널에 "원격 확인" 경고 |
| 안전 감시 BRAKE/EMERGENCY/HOLD, Autoware 정지 이유(횡단보도·앞 장애물 등)로 서 있음 | 이유 있는 정지 → 경로 안 건드림. 90초 넘으면 이유와 함께 경고. 패널에 "잠시 정지 · 횡단보도" |
| **목표 7 m 안에서 6초 서 있고 도착 신호 없음** | 도착으로 처리 (정지 모드, 문 엶, 기록 `arrive_near`). 규민 인계: 목표 4.5~6 m 앞에서 서는 쌍이 있음 |
| **경로 계획 출력(trajectory)이 3초 끊김** | 계획 컨테이너가 죽었다고 봄 → 바로 정지 모드 + 경고 + 멈춤. Autoware 를 다시 띄운 뒤 재시도(retry)하면 남은 정류장으로 경로를 다시 검 |
| 자율주행이 3초 풀려 있음 | 다시 전환 |
| 경로가 사라짐 | 남은 정류장으로 다시 설정 |
| 경로 변경 | 사이에 최소 4초 (연달아 넣으면 계획 쪽이 꼬이거나 죽음) |

### 차 안 버튼·정류장 호출 (12/15 정리)

| 상황 | 문열림 | 문닫힘 | 하차벨 |
|---|---|---|---|
| 정류장에 서서 문 열림 (DWELL) | 더 열어 둠 (누르고 있으면 계속) | 곧 닫고 출발. 갈 곳(도착지·호출)이 없으면 문만 닫고 여기서 대기 | 다음 정류장에 섬 |
| 문 닫고 떠나기 직전 (아직 그 정류장, 1 km/h 이하, 문 연 자리에서 3 m 안) | **같은 정류장에서 다시 엶** (버스처럼). 그 정류장 호출·도착지 버튼도 같음 | 이미 닫힘, 곧 출발 | 다음 정류장 |
| 달리는 중 | 거부 "주행 중에는 열 수 없습니다" | 이미 닫힘 | 켜기 = 다음 정류장에 섬, 다시 누르면 취소 |
| 정류장이 아닌 곳에 잠시 섬 (막힘 등) | 거부 "정류장이 아닌 곳…" | 이미 닫힘 | 다음 정류장 |
| 정류장에 서서 대기 (IDLE) | 여기서 엶 | 이미 닫힘 | **여기서 엶** (다음 정류장으로 가지 않음) |
| 출발 실패로 멈춤 (HALTED) | 정류장이면 열어서 내리게 하고, 닫으면 다시 출발해 봄. 길 가운데면 거부 "관리자 확인을 기다려 주세요" | 이미 닫힘 | |
| 비상정지 | 차가 선 뒤 열림(대피용) | 닫힘. 문이 열려 있으면 해제 안 됨 | |

- 문열림이 거부되면 이유를 기록에 남김 (`door_open_refused`: 상태·속도·정류장까지 거리·문 연 자리에서 움직인 거리)
- 주행 중 1초마다 위치를 기록 (`pose`) → `tools/lane_offset.py` 로 차로 벗어남 분석

### 유턴 (도서관 모서리, 25 m 앞에서 판단)

| 유턴 자리(가운데 반경 10 m) 둘레 물체 | 판단 |
|---|---|
| 움직이는 물체가 유턴 자리 안에 있거나 그쪽으로 다가옴 (맞은편 차·셔틀, 지나가는 자전거) | **기다림** |
| 뒤에서 같은 방향으로 따라오는 차 | 돎 |
| 유턴 자리의 사람·자전거·오토바이 | 15초까지 기다림. 그 뒤로도 안 움직이면 길가에 서 있다고 보고 돎 |
| 유턴 자리에 막 선 차 | 10초까지 기다림. 그 뒤는 주차로 보고 돎 (처음부터 서 있던 차는 바로 돎) |
| 종류 모르는 서 있는 물체 (콘·기둥·건물 점) | 3초 뒤 무시하고 돎 |
| 유턴 자리 밖에 서 있는 것 | 상관없이 돎 |
| 60초 넘게 기다렸는데 남은 게 서 있는 것뿐 | 돎. 움직이는 게 계속 있으면 기다리고 "원격 확인" 경고 |

- 기다릴 때: 안전 감시가 떠 있으면 속도 0 요청(자율주행 유지), 없으면 정지 모드 (`SHUTTLE_HOLD_VIA`)
- 물체 종류는 인지 결과의 label. 정답 객체(`PERCEPTION=gt`)면 종류가 오고, LiDAR 클러스터링은 전부 "종류 모름"이라 움직임만 봄

## 제어(성주)와의 연결

자세한 약속은 `INTERFACE.md`, 성주 코드에서 바꾼 것은 `control/README.md`.

| 누가 | 무엇을 |
|---|---|
| 판단 (`shuttle_v5.py`) | 호출·경로 설정·변경, 버튼·문·정차, 막힘 감지, 유턴 판단. `/shuttle/judgement/state`(2 Hz), `/shuttle/judgement/hold`(유턴 대기 요청) 보냄 |
| 안전 감시 통합판 (`control/safety_supervisor.py`) | 성주 TTC 4단계·정지 유지 그대로 + 속도 정책(15 km/h, 정류장 30 m 전 8, 3 m 전 2 km/h) + 판단 정지 요청 처리. **속도 제한은 이 노드 하나만** 냄. `/shuttle/safety/state`(5 Hz) 보냄 |
| 성주 `shuttle_node` | 같이 띄울 때는 안 띄움 (호출·경로는 판단이, 속도 정책은 통합판이 함) |

- **앞 자전거·킥보드·차 뒤따라가기 (12/15, 통합판 `follow`)**: 앞지르지 않고 **인지가 주는 실시간 속도**로 간격을 두고 따라감
  - 원하는 간격 = standoff 3 m + 1.5 초 x 앞 물체 속도 (11 km/h 면 약 7.5 m). 간격이 모자라면 앞 물체보다 조금 느리게, 남으면 조금 빠르게 (셔틀 상한 15 km/h 는 그대로)
  - 앞 물체가 1 m/s² 로 서도 부딪히지 않는 속도를 넘지 않음. 갑자기 서면 상대 속도 TTC 가 줄어 BRAKE / EMERGENCY 로 넘어감 (가짜: 11 km/h 자전거가 그 자리에 바로 서도 3.1 m 남기고 섬)
  - 같은 방향 3 km/h 넘게 가는 물체만 (차로에 서 있는 것·건너는 것은 원래 판단대로 정지)
  - 평균 속도 대신 실시간 속도를 쓰는 까닭: 자전거·킥보드 속도는 사람·경사마다 크게 다름(전동킥보드 법정 최고 25 km/h, 경사로 안정 속도 평균 약 17 km/h 연구). 셔틀 상한이 15 km/h 라 그보다 빠른 것은 어차피 따라잡지 못하고, 느린 것만 따라가면 됨
  - 가짜 결과: 7 / 11 / 13 km/h 자전거 → 7.2 / 10.8 / 12.6 km/h 로 간격 6.4 / 7.8 / 8.6 m (끄면 4.6 / 6.3 / 7.4 m, 원래 정지 곡선 평형)
  - 끄기: 통합판 CFG `follow=0`. 실제 Autoware 도 앞차 따라가기·멈춤을 하므로 CARLA 에서 둘이 겹칠 때 확인할 것
- 속도 제한은 Autoware 속도 선택기 입력 `/planning/scenario_planning/max_velocity_candidates` 로 냄 (원본은 선택기 출력 `max_velocity` 에 바로 내서 서로 덮어쓸 수 있었음). 1.9.0 에서 확인 필요
- 스프린터 앞 길이 4.676 m (축거 3.661 + 앞 오버행 1.015)
- 탑승 중에도 15 km/h (12/14 결정. 성주 v2 코드의 `PASSENGER_KMH = 10` 은 안 씀)

## 2대 운행

> 12/14 결정: 반대 방향이 실제로 되면(규민 차체 검사 + CARLA 주행 확인) 2대 반대 방향, 안 되면 **차 1대**. 확인 전까지 실행 기본은 1대.

- 반대 방향 후보 노선 `config/routes/circulation_v33zb_reverse_sprinter.yaml` (`tools/make_reverse_route.py` 로 지도에서 만듦, 약 4,020 m):
  정문 안쪽 → 개성재 → 도서관 북문 → 도서관 남문(이쪽) → 후문(북서행) → 양성재(건너편) → 정문
  - 캠퍼스 안에서 정문 안쪽 남동쪽 승강장으로 들어갈 길이 없어 정문은 정방향과 같은 승강장을 씀
  - 지도만으로 경로가 이어지는지 확인함. 차체 검사·CARLA 주행은 아직
- 정류장 ▲ = 정방향 셔틀, ▼ = 반대 방향 셔틀. 같은 승강장(개성재·도서관 북문·정문) 양보, 다른 셔틀을 유턴 판단 물체로 봄
- 가짜 시뮬레이터: `python3 sim_panel.py --fleet opposite` (A 패널 :8765, B 패널 :8766)
- 실제로는 Autoware 2벌이 필요해 노트북 한 대로는 어려움 → CARLA 자동 주행 차를 두 번째 셔틀로 쓰는 방법을 검토 중

## 결과 (가짜 시뮬레이터, 동결 지도 노선, 1시간 × 5회)

운행 방식 비교 (`experiments/compare_policies.py`, 표 `experiments/results/summary.md`)

![비교](experiments/results/compare.png)

- 아침(시간당 90명 가정)은 **정원 12명이 막음**: 평균 대기 약 22분, 1시간 안에 95%만 처리. 차 1대로는 시간당 60명 정도까지
- 손님이 있을 때는 운행 방식 차이가 거의 없음. 한산할 때 계속 순환이 대기 7.1분으로 가장 짧지만 주행 15.7 km 로 가장 김 (제자리 대기 7.4분·11.9 km)

차 대수·방향 비교 (`experiments/compare_fleet.py`, 표 `experiments/results/fleet_summary.md`)

![2대 비교](experiments/results/fleet_compare.png)

| 수요 | 1대 대기 | 2대 같은 방향 대기 / 대기+탑승 | 2대 반대 방향 대기 / 대기+탑승 |
|---|---|---|---|
| 아침 (90명/시) | 21.9분 | 5.2 / 14.4분 | 8.6 / 14.9분 |
| 평시 (30명/시) | 7.6분 | 4.5 / 12.7분 | 6.6 / 12.3분 |
| 한산 (6명/시) | 7.4분 | 4.2 / 12.2분 | 4.7 / 10.7분 |

- 2대면 아침 대기가 22분 → 5~9분. 반대 방향은 타는 시간이 짧아 손님이 적을수록 유리
- 수요 숫자는 가정임

## 알려진 문제 (12/15)

| 문제 | 본 것 | 원인 / 한 일 | 남은 것 |
|---|---|---|---|
| 시연 4a 유턴 맞은편 차에 안 기다림 | 판단 기록 `uturn_done wait_s 0` 두 번. 맞은편 차는 생겼는데 "지나감" 기록 없음 | 시연 스크립트 문제: 차를 직진만 시켜 굽은 길에서 차로를 벗어났고, 유턴 45 m 앞에서 너무 일찍 출발. → 맞은편 차로 점을 매 틱 따라가게, 셔틀이 유턴 25 m 앞에 오면 11 km/h 로 출발 | CARLA 에서 다시 확인 |
| 시연 5a 출발 직전 문열림에 안 다시 엶 | 문 닫고 2초 뒤 누름, 다시 열림 기록(`reopen`) 없음. 정차 오차는 0.4~0.5 m 로 정상 | 원인 못 짚음. 다시 열기 기준을 "문 연 자리에서 3 m 안"으로 넓히고, 거부 이유를 기록(`door_open_refused`)·시연 진행 기록에 패널 답을 남기게 함 | 다음 실행 기록으로 원인 확인 |
| 영상에서 이유 없이 섬 | 장면 3 (10분 전후) | 12/15 아침 판은 장애물을 안전 감시에만 가상으로 넣어 CARLA 화면엔 안 보였음. 지금 기본은 CARLA 에 실제 차·보행자를 세움 | |
| **중앙선 쪽으로 붙음 / 넘음** | 영상 7:10~7:20 후문 앞 교차로 회전, **7:50~8:10 도서관 모서리 교차로를 지나 도서관 북문 쪽 길** (차가 노란 선 위로 감, 7 km/h) | 판단·안전 감시는 속도만 바꾸고 핸들은 안 건드림 → 지도(레인렛)·Autoware 계획·제어 쪽. 규민 지도로 따로 돌릴 때는 문제없었다고 함. 이 길은 v3.3 에서 왕복 4차로로 바뀐 구간(차로 폭 3.35 m, 스프린터 폭 약 2 m 라 양옆 여유 0.67 m)이고 차종도 스프린터(`s90e_sprinter_brmap`)로 바뀜 | 다음 실행 때 RViz 초록 계획 경로를 볼 것: **경로가 중앙선에 붙으면 지도(규민)**, 경로는 가운데인데 차만 벗어나면 **차량 값·제어(성주, 축거 등)**. 기록으로 보려면 `python3 tools/lane_offset.py <lanelet2_map.osm> ~/auto_demo_*/shuttle/shuttle_log_*.jsonl` → 차로 넘은 시각·위치·레인렛 |
| 우분투 기본 동영상 앱이 녹화본을 못 엶 | "The specified movie could not be found" | 파일은 정상(ffprobe·VLC 로 열림) | |

### 가까이 갑자기 나타난 물체 (가짜 시뮬레이터, 15 km/h, 성주 안전 감시 켬, 12/15)

앞 범퍼에서 차로를 따라 d m 앞에 갑자기 넣었을 때 (가짜 차의 감속 모델 기준. 실제 스프린터·Autoware 지연은 CARLA 에서 다시 잴 것)

| d | 차로에 선 보행자 | 앞에 선 차 | 오른쪽 4 m 에서 건너는 보행자 (4 km/h) |
|---|---|---|---|
| 15~25 m | 정지, 3.5 m 남김 | 정지, 5 m 남김 | 정지하거나 감속(20 m 면 5 km/h 까지 줄이고 지나감) |
| 10 m | 정지, 3.5 m | 비상정지, 4.5 m | 비상정지 |
| 7 m | 비상정지, 1.5 m | 비상정지, 1.5 m | 비상정지 걸었지만 7 km/h 이하로 줄었을 때 차 옆 1 m 까지 옴 |
| 5 m 이하 | **못 섬 (닿음)** | **못 섬** | 감속만, 차 옆을 스침 |

- 킥보드(가짜, 인지 종류 bicycle): 차로에 서 있으면 15 m → 정지(3.4 m 남김), 7 m → 비상정지(1.2 m). 앞에서 같은 방향 11 km/h 로 가면 셔틀이 **뒤따라 11 km/h 로 감**(간격 약 7.8 m, 아래 "뒤따라가기"). CARLA 에서는 Autoware 가 비켜 가거나 따라가는지 볼 것
- 15 km/h(4.2 m/s)에서 서려면 반응 + 제동으로 약 5~6 m 가 필요 → 범퍼 앞 5 m 안에 갑자기 들어오면 물리적으로 못 피함 (실제 차도 같음)
- 대책 후보: 횡단보도·정류장·사람 많은 구간 속도 낮추기(지도 speed_limit 또는 안전 감시 구간 제한), 스프린터 비상 감속·여유 거리 다시 맞추기(성주 남은 일 t_emerg·standoff)
- CARLA 에서 같은 시험: 장면 패널에서 거리 10 / 7 / 5 m 로 "건너는 보행자"·"차로에 서 있음" (정답 인지는 보행자를 17.5 m 안에서 잡음)

## CARLA 에서 확인할 것

0. (12/15 확인) `frozen_up.sh` → `run_all.sh` 로 뜸, 속도 제한 후보 토픽 동작(성주 12/14), 정차 오차 0.42~0.48 m, T자 경유점, 가는 길 호출·하차벨·비상정지·호출 취소 시연 통과

1. `frozen_up.sh` → `run_all.sh` 가 그대로 뜨는지 (규민 인계 파일이 `~/campus_mobility_sim` 에 있어야 함)
2. 속도 제한: `ros2 topic echo /planning/scenario_planning/max_velocity` 에 통합판 제한(15 / 8 / 2 / 0 km/h)이 나오는지. 안 나오면 `control/README.md` 대로 토픽을 원본처럼 바꿈
3. 계획 죽음 감지 토픽: `ros2 topic hz /planning/scenario_planning/trajectory` 가 나오는지 (이름이 다르면 경고 없이 감지가 꺼짐)
4. 유턴 대기: 25 m 앞에서 부드럽게 서는지, 풀 때 게이트 비상정지가 풀리고 다시 출발하는지
5. 구간 경유점: 양성재 → 후문을 T자 삼거리로 가는지, 경유점을 지난 뒤 경로를 다시 걸어도 되돌아가지 않는지 (기록 `pass_via_point`)
6. 목표 앞 정지: 4.5~6 m 앞에서 선 쌍에서 6초 뒤 문이 열리는지 (기록 `arrive_near`), 그 자리가 승강장으로 괜찮은지
7. 유턴 판단 물체: 맞은편 차가 제때 잡히는지, 스프린터 미러가 객체로 잡히는 문제(자기 차 4 m 안 물체는 뺌)
8. 막힘 숫자: 횡단보도 양보처럼 정상으로 서는 시간이 20초를 넘는지
9. 정차 오차(`stop_err_m`), 출발 지연 → 도착 예상 시간 보정값(정차당 16초) 다시 맞추기

## 결정 기록

| 날짜 | 결정 |
|---|---|
| 11/21 | 할 일 없을 때 길 밖 대기 칸(park). 유턴은 물체 종류·움직임을 보고 대부분 돌고, 움직일 만한 것만 기다림. 2대면 반대 방향 |
| 11/24 | 스프린터 기본, 성주 코드가 올라올 때까지 판단 쪽을 약속(INTERFACE.md)에 맞춰 둠 |
| 12/14 | 2대 반대 방향은 실제로 될 때만, 아니면 1대. 목표 앞 정지는 7 m·6초 그대로. 탑승 중에도 15 km/h |
| 12/15 | CARLA 는 한 번 돌린 뒤 CARLA·Autoware 끄고 선샤인만 남김(`run_once.sh`). CARLA 없는 시험은 노트북 가짜 시뮬레이터로 |
| 12/15 | 앞에 자전거·킥보드가 있으면 앞지르지 않고 속도를 줄여 간격 두고 따라감. 속도는 실시간 측정값 |

## 파일

```
v5/
├─ shuttle_v5.py          판단 ROS 노드 (플래닝 시뮬레이터 / CARLA)
├─ run_all.sh             성주 안전 감시(통합판) + 판단 + 패널 한 번에
├─ run_v5.sh              판단 노드만 (컨테이너에 복사해서 실행)
├─ frozen_up.sh           동결 판 CARLA + Autoware 띄우기 (규민 run_frozen.sh 에서 구간 달리기만 뺌)
├─ INTERFACE.md           판단 ↔ 제어 토픽 약속
├─ sim_panel.py           가짜 시뮬레이터 + 버튼 패널 (ROS 필요 없음)
├─ shuttle_panel.html     버튼 패널 (노드·가짜 시뮬레이터 공용)
├─ control/
│   ├─ safety_supervisor.py  성주 v2 안전 감시 + 판단 연결 (바꾼 곳 [통합] 표시)
│   └─ README.md             성주에게: 바꾼 것과 까닭, 확인해 줄 것
├─ shuttle/
│   ├─ core.py            판단 로직 (상태머신, 호출, 문, 비상정지, 막힘 감지, 유턴, 목표 앞 정지, 계획 죽음)
│   ├─ stops.py           노선 파일 읽기 (지도 판 고르기, 구간 경유점)
│   ├─ backend_ros.py     Autoware AD API + 제어 상태·계획 출력 감시
│   ├─ backend_mock.py    가짜 Autoware (고장 넣기)
│   ├─ sim.py             가짜 시뮬레이터 (control=True 면 안전 감시도 같이)
│   ├─ control_loop.py    가짜 시뮬레이터 안에서 성주 안전 감시 돌리기
│   ├─ fleet.py           2대 운행 (배차, 승강장 양보)
│   ├─ panel.py           웹 패널 서버 + 터미널 입력
│   └─ carla_overlay.py   CARLA 화면 글자
├─ config/
│   ├─ routes/circulation_v33k_r1_sprinter.yaml, shuttle_platforms_v33k_r1_sprinter.yaml   규민 handoff4 사본
│   ├─ routes/circulation_v33zb_reverse_sprinter.yaml   반대 방향 후보
│   ├─ routes/old_v33d/   옛 지도 노선·유턴 (SHUTTLE_MAP=v33d)
│   ├─ uturns_v33zb.yaml  지도에서 뽑은 유턴 (도서관 모서리)
│   └─ park.yaml          대기 칸 (지금은 비어 있음)
├─ tests/                 test_scenarios.py, test_fleet.py, test_integration.py (64개)
├─ experiments/           compare_policies.py, compare_fleet.py, demo_run.py, results/
└─ tools/                 extract_uturns.py, lanelet_route.py, make_reverse_route.py (지도 도구),
                          check_autoware.sh (안 움직일 때 점검), fake_control.py (제어 없이 연결 시험),
                          log_summary.py (판단 기록 -> 표), carla_oncoming.py (CARLA 유턴 맞은편 차 장면, 손으로 띄우는 판),
                          auto_demo.py (CARLA 자동 시연 + 녹화), run_once.sh (띄우기 -> 시연 -> 끄기 한 번에),
                          lane_offset.py (주행 기록 vs 레인렛: 차로 벗어남), make_route_path.py (레인렛에서 노선 모양 뽑기, 시험용),
                          yaml2json.py (PyYAML 없는 PC 용 json 사본), build_web_panel.py (브라우저판 패널 묶기), carla_scene.py (CARLA 도중 장애물·보행자 넣고 빼는 웹 패널)
```

## 환경 변수

| 이름 | 기본 | 뜻 |
|---|---|---|
| `SHUTTLE_MAP` | v33zb | `v33d` 면 옛 지도 노선 |
| `SHUTTLE_VEHICLE` | sprinter | `prius` 는 `SHUTTLE_MAP=v33d` 일 때만 |
| `SHUTTLE_ROUTE` | | 노선 파일 경로 직접 지정 |
| `SHUTTLE_OPERATION` | demand | `circulate` = 호출 없어도 순환 |
| `SHUTTLE_DIRECTION` | forward | `reverse` = 반대 방향 노선 (2대 운행 B) |
| `SHUTTLE_IDLE_MODE` / `SHUTTLE_IDLE_HOME` | park / 1 | 할 일 없을 때 `park` / `home` / `stay` |
| `SHUTTLE_DWELL_SEC` | 5 | 정차 시간 |
| `SHUTTLE_WATCHDOG` / `SHUTTLE_UTURN_GATE` | 1 / 1 | 0 이면 끔 |
| `SHUTTLE_STUCK_SEC` / `SHUTTLE_STUCK_ALERT_SEC` | 20 / 40 | 막힘 1·2단계 |
| `SHUTTLE_NEAR_GOAL_M` / `SHUTTLE_NEAR_GOAL_SEC` | 7 / 6 | 목표 앞 정지를 도착으로 보는 기준 |
| `SHUTTLE_PLANNER_DEAD_SEC` | 3 | 계획 출력이 이만큼 끊기면 멈춤 |
| `SHUTTLE_ROUTE_CHANGE_MIN_SEC` | 4 | 경로 변경 사이 최소 간격 |
| `SHUTTLE_TRAJ_TOPICS` | /planning/scenario_planning/trajectory,/planning/trajectory | 계획 살아 있음을 볼 토픽 |
| `SHUTTLE_UTURN_APPROACH_M` / `_CHECK_R` / `_CLEAR_SEC` | 25 / 30 / 2 | 유턴 판단 |
| `SHUTTLE_OBJECTS_TOPIC` | /perception/object_recognition/objects | 유턴 판단 물체 |
| `SHUTTLE_HOLD_VIA` | auto | 유턴 대기 방법 `auto` / `control`(속도 0 요청) / `stop`(정지 모드) |
| `SHUTTLE_SAFETY_TOPIC` | /shuttle/safety/state | 제어 상태 토픽 |
| `SHUTTLE_UI_HOST` / `SHUTTLE_UI_PORT` | 127.0.0.1 / 8765 | 휴대폰으로 누르려면 0.0.0.0 |
| `SHUTTLE_CARLA_DRAW` | 1 | 0 이면 CARLA 글자 끔 |
| `SV` / `SV_ENABLE` (run_all.sh) | 1 / on | `SV=0` 판단만, `SV_ENABLE=off` 안전 감시는 판단·기록만 |

## 상태

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> STARTING: 호출 / 도착지 / 하차벨 / 대기 장소로 / (순환 운행)
    STARTING --> MOVING: 경로 설정 + 자율주행 전환 성공
    STARTING --> HALTED: 실패
    HALTED --> STARTING: retry
    MOVING --> MOVING: 가는 길 호출 -> 목표 앞당김 / 취소 -> 목표 늘림\n유턴 앞 맞은편 차 -> 대기\n막힘 -> 경로 다시 걸기 / 경고
    MOVING --> DWELL: 도착 (요청 있음) / 목표 앞 정지 6초
    MOVING --> HALTED: 계획 출력 끊김
    MOVING --> IDLE: 도착 (대기하러 온 곳)
    DWELL --> STARTING: 문 닫힘
    DWELL --> DWELL: 문열림·호출·하차벨 = 연장
    IDLE --> DWELL: 여기서 호출 / 문열림
    MOVING --> ESTOP: 비상정지 (어느 상태에서든)
    ESTOP --> MOVING: 해제 (차 정지 + 문 닫힘)
```

## 변경 이력

- 11/21: loop8 두 판(플래닝 시뮬레이터판·CARLA판) 합침, 판단 로직 분리, 막힘 감지, 유턴 맞은편 차 판단, 가짜 시뮬레이터·시험·운행 방식 비교, 2대 운행(반대 방향 후보), 대기 칸
- 11/24: 스프린터 기본, 제어 연결 약속(INTERFACE.md)·가짜 제어 노드, 이유 있는 정지 구분, 정류장 접근 감속 반영
- 12/14: 동결 지도(v3.3zb·v33k)로 옮김, 구간 경유점, 후문 섬 유턴 뺌, 목표 앞 정지 = 도착, 계획 죽음 감지, 경로 변경 간격,
  성주 v2 안전 감시 통합(속도 제한 한 노드로, 판단 정지 요청, 탑승 15 km/h), 판단+제어 같이 도는 가짜 시뮬레이터, `frozen_up.sh`·`run_all.sh`, 시연 장면 `demo_run.py`
- 12/15: 성주 12/14 수정 합침(막힘 시간은 이유 없는 정지만, STALL `free_since`). 차 안 버튼 정리(출발 직전 다시 열기, 정류장 대기 중 하차벨 = 여기서 내림, 상황별 안내 문구, 출발 실패로 정류장에 멈추면 문 열기), 조사 자연스럽게("도서관남문으로").
  CARLA 자동 시연 `auto_demo.py`·`run_once.sh`(실제 장애물, 맞은편 차 차로 따라가기, 녹화 mkv → mp4). PyYAML 없어도 돎(json 사본). 패널 노선도에 실제 달린 길.
  주행 위치·문열림 거부 이유 기록, `lane_offset.py`, CARLA 장면 패널 `carla_scene.py`(아직 CARLA 에서 안 돌려 봄). CARLA 시연 14장면 중 12 통과, 알려진 문제 정리
