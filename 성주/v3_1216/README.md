# 성주 12/15–16 작업 정리 (제어 + 통합 시험)

찬일 데스크탑(CARLA 0.9.15 + Autoware 1.9.0, 규민 지도 v3.26/v3.3zb, 스프린터)에서 한 작업입니다.
찬일·규민 원본 폴더는 건드리지 않았고, 모든 수정은 `~/sj/speedwagon_cbnu` 복사본에서 했습니다.
이 폴더에는 **수정한 파일 사본(`modified/`)**, **수정을 다시 적용하는 패치 스크립트(`patches/`)**, **새 도구(`tools/`)**, **Autoware 설정 덮어쓰기(`config/`)**가 들어 있습니다.

## 1. 팀원별로 꼭 볼 것

### 찬일 (판단·경로)
1. **경로를 최단 경로로 바꿈** (`fix_1215j/k`, `fix_1216l/m/n`) → 아래 3절
2. **고리 모양 경로를 보내면 Autoware 경로 계획(mission_planner)이 무한 반복에 빠짐**
   - gdb: `RouteHandler::getPreviousLaneletsWithinRoute` 에서 끝나지 않음 (`logs/mp_bt.txt`)
   - 예: "호출이 없어 개성재로 가서 대기" 경로(캠퍼스 한 바퀴), 시작 정류장을 잘못 안 상태에서 출발 차선으로 되돌아오는 경로
   - 이후 모든 경로 요청이 응답 없음 → Autoware 재시작 필요
3. **판단 노드가 재시작하면 항상 "정문에 있다"고 가정** → 순간이동·재시작 뒤 엉뚱한 경로. `fix_1216n` 으로 시작 위치 15 m 안 정류장을 출발 정류장으로 잡게 함
4. **유턴 대기가 클러스터링 물체 ID 바뀜에 계속 리셋됨** → `fix_1215b` (같은 자리 1.5 m 안이면 서 있던 시간 이어받기), `fix_1216o` (0.5 s 이상 보일 때만 유턴 대기)
5. `demo_down.sh keep-carla` 로 Autoware만 내리면 CARLA가 응답을 멈춤(2회). 동기 모드 tick 이 끊겨서로 추정. 지금은 CARLA까지 다시 띄우는 것이 안전
6. GitHub 에 12/15 16:05·16:31 "Add files via upload" 두 커밋은 바뀐 파일이 없음(패널 업데이트가 안 올라감)

### 규민 (지도·인지)
1. **1.9.0 횡단보도 모듈이 클러스터링 UNKNOWN 물체에서 무한 재귀** (양성재 출발 멈춤의 원인)
   - gdb: `CrosswalkModule::findEgoPassageDirectionAlongPath → crossed_with_constraint_impl` 재귀 (`logs/bpp_bt.txt`)
   - 해결: `config/sj_crosswalk.param.yaml` (`target_object.unknown: false`)
2. **유턴 전 차선 변경이 UNKNOWN 물체(길가 나무 등)로 막힘** (북문 유턴 정지)
   - 해결: `config/sj_lane_change.param.yaml` (`target_object.unknown: false`)
3. 두 설정은 `config/sj_veh_cw.override.yaml` (규민 `s90e_sprinter_brmap.override.yaml` + 2줄)로 마운트
4. **도서관 북문은 막다른 길**: 모서리 유턴(lanelet 52803, 반경 4.0 m)을 빼면 북문에서 나갈 경로가 없음. 스프린터에 매우 빡빡해서 유턴 입구에서 섰다 출발하면 바깥으로 4 m 밀려 `Ego is out of route` 된 적 있음
5. 지도에 교차로 `turn_direction` 태그가 없어 좌회전 깜빡이가 안 켜짐
6. 행동 계획 컨테이너가 새 경로를 받을 때 죽는 문제(exit -6) 1회 재현
7. 발표 꾸밈 판 v5.1f 를 주행에 쓰는 `TOUR=1` 옵션을 `frozen_up.sh` 에 추가(`fix_1216q`). 아직 주행 시험 전

### 성주 (제어)
- 안전 감시기 패치 9개 → 아래 4절

## 2. 실행 방법 (데스크탑)

```bash
# 1번: CARLA + Autoware (크로스워크·차선변경 설정 포함). CARLA 새로 띄울 땐 WORLD=1, 꾸밈 판은 TOUR=1
cd ~/sj/speedwagon_cbnu/찬일2/v5 && PERCEPTION=clustering VEH_COMPOSE=$HOME/sj/sj_veh_cw.override.yaml WORLD=1 bash frozen_up.sh
# 2번: 판단 + 안전 감시 (반드시 ~/sj 쪽). 30초 안에 정류장 호출
bash ~/sj/speedwagon_cbnu/찬일2/v5/run_all.sh
# 3번: 장애물 패널 :8770
cd ~/sj/speedwagon_cbnu/찬일2/v5 && ~/campus_mobility_sim/.venv-carla/bin/python tools/carla_scene.py
# 4번: 카메라 + YOLOv8 (가상환경 ~/sj/venv-cam)
cd ~/sj && export DISPLAY=:0 && ~/sj/venv-cam/bin/python ~/sj/cam_yolo.py --pos 0,0
# 6번: 교내 차량·학생
~/campus_mobility_sim/.venv-carla/bin/python ~/sj/campus_life.py --cars 4 --walkers 12
# 7번: 건물 번호 이름표
~/campus_mobility_sim/.venv-carla/bin/python ~/sj/campus_labels.py
```

- 셔틀이 꼼짝 못 하면: `~/campus_mobility_sim/.venv-carla/bin/python ~/sj/teleport_ego.py X Y YAW` (지도 좌표) → 판단 노드 재시작
  - 유턴 출구 뒤 `691.8 663.2 144`, 남문 앞 `595.2 554.7 153`, 양성재 `213.9 551.0 -65.8`
- 접촉 잠금 해제: `ros2 topic pub -1 /safety_supervisor/cmd std_msgs/msg/String '{data: clear}'`
- 예전 순환 노선으로 되돌리기: `SHUTTLE_DIRECT_LEGS=none bash run_all.sh`

## 3. 최단 경로 (판단 노드)

- 모든 구간에서 Autoware 최단 경로(사이 정류장 경유점 없음). 예: 정문→개성재 2,986 → 636 m, 개성재→북문 2,947 → 333 m
- 지도 오프라인 분석 도구: `tools/route_dryrun.py`, `tools/path_show.py` (lanelet2 osm 을 직접 읽어 정류장 30쌍 최단 경로·노선 밖 도로 길이 계산)
- 시험 주행으로 찾은 예외 (`DIRECT_ON` = 경유 정류장, `DIRECT_XY` = 경유 좌표):
  - 남문 도착(정문·북문·개성재 출발): 최단 경로가 남문을 지나 작은 블록을 110–125° 급커브로 돌아옴(정지 발생) → 양성재 또는 후문 경유
  - 양성재 출발 → 개성재·북문·정문: 동쪽에서 되돌아 좁은 길 1 km → 남문 경유
  - 정문 도착(후문·남문·양성재 출발): 주차장 길(도로 1200) 대신 위 길(도로 1333)
  - 남문→후문: 주차장 느낌 길이지만 최단이라 허용
- 시험 결과: 양성재→남문, 남문→개성재, 후문→개성재, 개성재→후문, 정문→개성재, 남문→양성재, 개성재→남문(수정 후), 후문→정문(수정 후), 남문→후문, 개성재→북문, 북문→정문 통과. 양성재→개성재(수정 후)·나머지는 재시험 필요

## 4. 안전 감시기 (safety_supervisor.py)

| 패치 | 내용 |
|---|---|
| fix_1215 | 접촉 잠금: 움직이며 0.5 m 이내 접근 또는 범퍼 앞(0.4 m)에서 물체가 사라지면 운영자 `clear` 까지 정지 (쓰러진 보행자를 끌고 가던 문제) |
| fix_1215c | 클러스터링 UNKNOWN 은 속도 0·ID 가 계속 바뀜 → 위치 연관 + 1초 직선 맞춤으로 속도 직접 추정 |
| fix_1215d | 카메라(YOLOv8)-라이다 연결: 카메라 상자 방향각 안의 가장 가까운 라이다 물체에 이름(사람·차) |
| fix_1215e | 카메라 평지 거리 추정, 라이다가 못 잡는 먼 사람은 "카메라 전용" 물체(감속만, 급정지 안 함) |
| fix_1215f | BRAKE 감속 지시를 고정 4 m/s² 대신 필요 감속도 기준 |
| fix_1215g/h | 사람이 차로 안·차로 쪽으로 걸어오면 양보 정지, 35 m부터 7 km/h |
| fix_1215i | HOLD 는 BRAKE 이상이 없으면 해제(건너간 사람 때문에 계속 서 있던 버그), 양보 정지점 7.5 m (Autoware obstacle_stop `stop_margin` 5.0 m 바깥), 0.6 m/s² |
| fix_1216o | 판단 노드 정지 요청(유턴 대기)은 1.5 m/s² 로 완만하게 |

- 보행자 횡단(15 km/h, 오른쪽 4 m, 1.4 m/s) 결과
  - 수정 전: 20·15 m 충돌 직전 급정지, 10 m 충돌 후 끌고 감
  - 수정 후: 카메라가 약 38 m에서 사람을 보고 20 m 앞부터 감속, EMERGENCY 없음. 라이다 클러스터링은 사람을 6–10 m에서야 잡음
  - 10 m 는 물리적 한계(나타난 뒤 약 1.5초)

## 5. 캠퍼스 꾸미기 시험 결과

- CARLA 실행 중 상자에 색 입히기(`apply_color_texture_to_object`): API 는 성공하지만 화면 색 변화 없음 → 불가
- 색 선: 조명 때문에 흰색으로만 보임. 글자는 잘 보여서 **건물 번호 이름표(OSM 84동)** 채택
- 영상 수준(CARLA 기본 Town) 그래픽은 Unreal 에디터 작업이 필요 → 발표 전 불가
- 규민의 발표 꾸밈 판 v5.1f(사진 기반 외벽, 정문, 꾸밈 957개)를 주행 월드로 올리는 `TOUR=1`/`TOUR=16` 옵션 추가

## 6. 남은 일
- `TOUR=1` 로 한 바퀴 성능 확인, 날씨(그림자), 시연 녹화
- GNSS 측위 노드(GPS+IMU+속도 칼만 필터, GT 측위와 같은 토픽) — 설계만
- 교차로 turn_direction 태그(깜빡이)
- 찬일 원본에 반영할지: 최단 경로·예외 표, 시작 위치 판단, 유턴 대기 디바운스

데이터 (c) OpenStreetMap contributors, ODbL 1.0
