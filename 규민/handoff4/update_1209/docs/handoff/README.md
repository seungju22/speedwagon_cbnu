# 캠퍼스 셔틀 시뮬레이션 인계(지도·인지·통합 실행)

11/27 동결 판 기준. 판단·제어 쪽 팀원이 이 판 위에서 바로 돌려 볼 수 있게 정리.
숫자는 모두 잰 기록에서 옮김. 출처는 괄호 안 파일.

아래 경로는 이 폴더(규민/handoff4/) 기준. integration/logs/ 로 시작하는 것은 올리지 않은 로컬 기록 자리(integration/docs/sNN_report.md 보고서와 docs/problem_log.md도 올리지 않음)
기준표 원본(docs/map_done_criteria.md)은 올리지 않음. 결과 요약은 이 README.

## 설치
- 저장소의 규민/handoff2, handoff3, handoff4를 이 순서로 같은 자리에 복사함. 뒤의 것이 앞의 것을 덮음. 스크립트와 compose 오버레이가 ~/campus_mobility_sim을 기준으로 씀

    cp -r 규민/handoff2/. ~/campus_mobility_sim/
    cp -r 규민/handoff3/. ~/campus_mobility_sim/
    cp -r 규민/handoff4/. ~/campus_mobility_sim/

- CARLA 0.9.15 자리, .venv-carla(carla==0.9.15, numpy, shapely, matplotlib), Autoware 이미지는 규민/handoff2/docs/handoff_2/handoff_2_README.md를 따름
- handoff4에는 동결 판 순환에 쓰는 도구 중 handoff3 뒤에 생긴 것(구간 목표·도착 감시, 결과 요약, 객체 기록)과 컨테이너용 Lanelet2 사본 integration/maps/s96c_v33zb/OpenDriveMap/ 도 들어 있음

## 판
- 도로망(xodr) v3.26, Lanelet2 v3.3zb, 정류장 v4, 30쌍 v4.1
- 레이어 v4.17 + 건물 v5.0(회색 상자). 외벽 붙인 v5.1은 둘러보기·발표 그림 전용
- 둘러보기 길(시연용, 외벽 v5.1b 월드를 올린 CARLA에서): .venv-carla/bin/python integration/docs/tools/s104_tour.py 실행 뒤 Space. 정문 -> N2 -> N13 -> 중앙도서관, 약 135 s. 아직 올리지 않은 도구임(작업 104)
- 차: 스프린터, 조향 한계 0.77 rad, 새 브레이크 지도
- 인지: LiDAR 클러스터링(최소 점 5), 추적 속도 끔, 건물·정류장 시설 점 지움
- 파일 목록과 sha256: docs/handoff/frozen_list.tsv(11/27 고정, 33개. 해시 map/maps/frozen_1127.sha256)
- GitHub에 올린 사본은 지면 판 json의 src_v416 칸 하나만 다름(docs/handoff/frozen_list_upload_note.txt)

## 잰 결과(동결 판)
- 순환: 1바퀴 6/6 두 번(11/26, 11/27), 1바퀴 4/4에서 컨테이너 죽음으로 끊김 한 번(11/26). 턱 0틱, 거짓 객체 정지 0, 충돌 0
- 같은 구간 세 번 차: 걸린 시간 7 s 이하, 정차 앞뒤 0.065m 이하, 완만 RMS 0.017m 이하, 배율 0.012 이하
- 정차 오차 앞뒤 -0.398~-0.463m, 옆 0.032m 이하. 실시간 배율 0.945~0.979
- 연속 3바퀴: 11/27 시연 조건으로 완주 3바퀴, 18/18 도착, 턱 0, 거짓 정지 0, 충돌 0, 컨테이너 죽음 0
- 같은 부팅 세 바퀴 차: 걸린 시간 8 s 이하, 정차 앞뒤 0.056m 이하, 배율 0.011 이하(integration/docs/s99c_report.md)
- 11/27 연속 3바퀴는 배터리·보통 전원 프로필에서 잰 값, 실시간 배율 0.952~0.976. 그날은 부팅 때부터 AC가 빠져 있었음(11/28 upower 기록으로 확인). 3바퀴 구간 5·6은 배터리 20% 밑에서 절전 프로필로 바뀐 조건이라 시간·배율 차에서 뺌
- 출처: docs/map_done_criteria.md 맨 앞 두 절, integration/docs/s99b_report.md, s99c_report.md, s100_report.md

## 시나리오 회귀(동결 판, 11/27, AC 전원)
- 칸: 시나리오 / 속도 km/h / 판정 / 첫 검출 m / 최소 거리 m / 충돌
  - B1 횡단보도 / 15 / 못 넘음(첫 검출 8.67 < 12.9) / 8.67 / 5.16 / 0
  - B2 돌발 / 15 / 통과 / 16.84 / 2.25 / 0
  - B6 북문 앞 무리 / 15 / 통과(11/30 두 번, 꼬리 대기 30 s) / 21.83·20.21 / 1.81 / 0
  - A1 콘 / 10 / 못 넘음(비켜 지남, 최소 0.03 < 2.0) / 17.89 / 0.03 / 0
  - C1 앞 자전거 / 15 / 통과(한 번 값) / 15.01 / 5.0 / 0
- B6: 11/27은 정지 유지 15 s를 채우기 0.5 s 전에 회차가 끝나 끊김(17.82 m). 11/30 회차 끝을 30 s 늦춘 도구(integration/docs/tools/s101_run_loop_scn.sh)로 두 번 다시 잼. 두 번 모두 정지 유지 15.0 s, 충돌 0, H 1. 구간 4 하나로 돎(integration/docs/s102_report.md 2a)
- B1·A1은 동결 전 판 회귀(11/17)와 같은 원인(B1 LiDAR 첫 검출 늦음, A1 서지 않고 비켜 지남. integration/docs/s100_report.md 4절)
- 출처: integration/logs/s99c/b/results.txt, 다시 판정 integration/logs/s100/b/results_s100.txt, B6 다시 잼 integration/logs/s102/b/results.txt

## 한 줄 실행
CARLA를 먼저 띄움.

    ~/carla/CARLA_0.9.15/CarlaUE4.sh -RenderOffScreen -quality-level=Low &

그다음 순환 한 바퀴(처음에는 world를 붙여 월드·레이어를 올림).

    bash docs/handoff/run_frozen.sh my_run1 world

- 같은 CARLA에서 다시 돌릴 때는 world를 빼도 됨. 판이나 인지 설정을 바꿨으면 world를 붙여 처음부터 다시 올림
- 구간을 바꾸려면 LOOP_SEGS=<구간 파일>, 출발 자리는 SPAWN_OVR=x,y,z,roll,pitch,yaw(CARLA 좌표)
- 결과: integration/logs/handoff/sum_my_run1.txt(구간 도착·시간·정차 오차·실시간 배율)
- 메모리: 이 노트북(가용 12.7 GiB)에서 CARLA와 Autoware를 같이 돌리면 가용이 1.4~4 GiB까지 내려감. 동결 판 + 시연 설정 순환은 주행 중 1.4~2.4 GiB(11/27 두 부팅, 부팅마다 다름. 브라우저 탓 아님).
- 주행 중 가용 2 GiB 밑은 경고로만 적음. 멈춤 기준은 아래 1 GiB 하나
- 노트북 전원을 꽂고 돌림. 11/27 연속 3바퀴는 배터리로 돌았고, 20% 밑에서 GNOME이 절전 프로필로 바꾼 뒤 실시간 배율이 0.97 -> 0.6으로 떨어짐. 배터리·보통 프로필일 때 배율은 0.952~0.976으로 AC 때와 비슷함
- 전원 감시: s100_run_loop_scn.sh·s101_run_loop_scn.sh는 회차 도중 AC가 빠지거나 절전 프로필이 되면 경고를 남기고, 구간마다 AC·배터리·절전 표시를 pw_<회차>.txt에 적음
- s101_run_loop_scn.sh는 회차 시작 전 확인에서 AC가 아니면 새 회차를 띄우지 않고 5분마다 다시 봄. 30분 넘으면 멈춤
- 띄우기 전 가용 메모리 10 GiB 이상 확인. 가용 1 GiB 밑이 30초 이어지면 Autoware 컨테이너, CARLA 순서로 내림

## 파일 자리
- 도로망: map/maps/v326/cbnu_campus_v326.xodr
- Lanelet2: map/maps/v33zb/lanelet2_map.osm(컨테이너에는 integration/maps/s96c_v33zb/OpenDriveMap 사본을 integration/config/s96c_v33zb_map.override.yaml로 마운트)
- 정류장(승강장 11곳, 문 자리): map/data/shuttle_platforms_v33k_r1_sprinter.yaml
- 30쌍: integration/config/s97_pairs30_v41.json
- 순환 노선: map/data/routes/circulation_v33k_r1_sprinter.yaml, 구간 6개 integration/config/s90e_seg_L.txt
- 정류장 6곳(map/data/stops_v3.yaml): 정문, 도서관 북문, 도서관 남문, 개신문, 양성재, 후문. 승강장 11

## 인지 설정과 끄고 켤 수 있는 것
- 회차 스크립트 integration/docs/tools/s99_run_loop_scn.sh의 모드 인자
  - clustering: LiDAR 클러스터링 객체를 계획에 넣음(기본)
  - car: CARLA 정답 객체(차 시점)를 넣음. 인지를 빼고 계획만 볼 때
- 환경 변수
  - CLMIN: 클러스터 최소 점(기본 5)
  - BLDCROP=0: 건물 점 지움 끔. POLYS: 시설 다각형 파일
  - RAIN=1|2: 비 9·25 mm/h 점군 열화
  - SPEED_KMH=10: 최고 속도 10 km/h
- 추적 속도: 기본 끔. 켠 판 설정 integration/config/s98b_sprinter_brmap_trkonly.override.yaml(VEH_COMPOSE로 줌). 시험 결과는 아래 알려진 문제

## 기동 확인·감시가 하는 일
- 회차 시작 전 확인: 판 이름과 지도·차 설정 해시를 찍고, 필요한 파일이 있는지, 레이어 상태 파일이 이번 월드 것인지 봄. 못 넘으면 Autoware를 안 띄움(integration/logs/<OUTD>/preflight_<회차>.txt). s101 판은 AC 연결도 봄
- 기동 확인: 주행 보내기 전 인지 컨테이너가 살아 있고 점군이 5 Hz 이상 나오는지 봄(startchk_<회차>.txt). 실패하면 그 회차는 도구 실패로 적음
- 살아 있음 감시: Autoware 노드가 죽으면 기동 중인지 주행 중 몇 구간인지 적고, 주행 중이면 남은 구간을 안 돎(phase_<회차>.txt, integration/logs/container_deaths_s98.csv)

## 알려진 문제
- 쌍 11(도서관 남쪽 -> 정문 안쪽 남동), 쌍 21(양성재 북서 -> 정문 안쪽 남동): 목표 4.5~6 m 앞에서 섬. 쌍 11은 11/24·11/25 네 번 모두, 21은 다섯 번 중 두 번 도착. 지도 쪽으로는 안 바뀜(integration/docs/s98b_report.md 2b)
- 쌍 22(양성재 북서 -> 도서관 북문): 레인렛 75434에서 섬. 행동 계획의 주행 가능 면이 차 2 m 뒤에서 끊겨 경로 최적화가 '면 밖'으로 정지(docs/handoff_planning.md 8절)
- B7 어린이 돌발: 몸 점이 적어 검출 4.52~6.34 m. 7번 중 통과 3, 움직이는 중 충돌 3(docs/perception_scenarios.md)
- B8 가로수 옆 보행자가 차로로: 첫 검출 9.79 m, 차체 폭 안에 든 뒤에야 섬. 움직이는 중 충돌(docs/handoff_planning.md 9절)
- D6 교차로 가로지르는 차: 37 m에서 잡으나 클러스터 객체는 라벨 UNKNOWN이라 dynamic_obstacle_stop 대상이 아님. 3.6~3.8 m 앞에서 서다 닿음(handoff_planning.md 4·5절)
- E2 밤: 밤에도 LiDAR 검출 방식은 같음. 첫 검출 11.13 m로 기준 12.9 m 못 넘음. 그 자리는 10 km/h 구간이고 10 km/h 정지 거리 6.6 m(계산값)보다 4.53 m 김(perception_scenarios.md)
- 추적 속도: 켜면 보행자(1.2 m/s) 속도가 1.7 s 동안 0~0.32 m/s 로만 나옴. B8 두 번 중 충돌 1. 그래서 끄고 보행자 구간 10 km/h로 보완(handoff_planning.md 11절)
- 컨테이너 죽음: 런치 로그 기준 10번(11/27까지). 주행 중 다섯은 모두 behavior_planning_container가 새 경로 받을 때(RCLError guard condition, exit -6). 11/27 첫 부팅은 순환 7번째 경로(2바퀴 구간 1)에서 죽음. 11/27 연속 3바퀴·회귀 두 회차는 0번(경로 18번 + 회귀 5구간). 다시 띄우면 됨(handoff_planning.md 10절, 표 integration/logs/s99b/container_deaths_s99b.txt)
  - 메모리 탓 아님으로 봄: 커널 OOM 기록 0, 그 프로세스 메모리 평평(379 -> 394 MiB), 종료 신호 abort(-6). 계획 쪽 몫(docs/handoff_planning.md 10절)
  - 시연 중 죽으면: CARLA는 그대로 두고 Autoware만 다시 띄움(bash docs/handoff/run_frozen.sh <새 이름>, world 빼고). 기동 확인 ok까지 198 s(11/27 같은 절차로 잰 값)
- 순환 구간 3(후문 안쪽 -> 도서관 남쪽) 실시간 배율 0.940~0.957(11/25·11/26·11/27, 다른 구간 0.955~0.979). 물체 수로는 설명 안 됨(integration/docs/s99_report.md 1d)

## 계획 쪽에 넘긴 질문
- docs/handoff_planning.md에 모아 둠. 주로 클러스터 UNKNOWN 객체를 가로지르는 물체로 미리 세우는 법, 주행 가능 면 밖 정지, 목표 앞 정지

## 물어볼 곳
- 지도·인지·통합 실행: 규민(팀 저장소 규민/ 폴더)
- 문제 해결 일지: docs/problem_log.md(문제·원인·참고 자료·시험·숫자). 올리지 않음, 로컬에만 있음
- 지도 출처: OpenStreetMap 기여자(ODbL). Map data (c) OpenStreetMap contributors

## 지도 다시 만들기(OSM -> xodr -> Lanelet2)
- 처음부터의 순서는 저장소 규민/handoff3/docs/handoff_3/map_reproduce.md(OSM 받기, 도로망 만들기, Lanelet2 바꾸기). 이 폴더 docs/handoff_3/ 에도 같은 이름 사본 있음
- 그 뒤 판마다 만든 스크립트를 차례로 돌림. 이번 판의 마지막 둘: map/scripts/s97_make_v326.py(v3.25 -> 도로망 v3.26), map/scripts/s96c_make_v33zb.py(v3.3za -> Lanelet2 v3.3zb). 바꾼 것은 map/maps/v326/v326_changes.json, map/maps/v33zb/v33zb_changes.json
- 판 이름과 해시가 frozen_list.tsv와 같으면 같은 지도임
