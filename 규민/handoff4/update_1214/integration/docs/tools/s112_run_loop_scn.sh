#!/bin/bash
# 12/14: s106_run_loop_scn.sh 사본(s106 은 그대로). 바꾼 것 하나: PW_ALLOW_BAT=1 이면 회차 시작 전 확인이 AC 0 이어도 막지 않고 기록만(12/13 결정: 발표장 충전기 없음)
#   PW_ALLOW_BAT 를 안 주면 s106 과 같음(AC 아니면 기다림). 잠금 파일·자기 다시 부르기 막음 이름은 s106 그대로(두 판이 같은 때 못 돎)
# 12/5: s105b_run_loop_scn.sh 사본. 바꾼 것 셋(나머지 그대로). 결정 2(①② 누른 뒤 결과까지 줄이기)에서 옴
#   (1) 출발 전 확인(도구 실패 파일·alive_watch·전원 감시·기동 확인 약 25 s)과 objbag 처리 시간 토픽 찾기를 출발 문 앞으로. 출발 문은 기동 확인이 ok 1 일 때만 READY
#       기동 확인 실패면 READY 를 안 쓰고 평소처럼 내림 -> run_scn 이 Autoware 만 다시 띄우고(GATE_TAG = 처음 이름) 그쪽이 READY. 기다리는 중 도구 실패도 문을 닫음(GATE_CANCEL 4)
#       기록기(track·시나리오·objbag·objlog·cw·trajdev)는 그대로 GO 뒤에 켬(기다리는 동안 멈춘 줄이 요약에 섞이지 않게)
#   (2) 요약 둘(s80_run_summary·s92_stop_summary)을 브리지·컨테이너 내리기 앞으로 옮기고, 끝나면 GATE_DIR/DONE_<GATE_TAG> 를 씀(메뉴가 결과 줄을 먼저 찍음)
#   (3) 자기 다시 부르기 막음 이름 RUNLOOP_S106_ACTIVE, 잠금 파일 s106_run_loop.lock
# (s105b 원문 머리 주석)
# 12/4: s104_run_loop_scn.sh 사본. 바꾼 것 넷(나머지 그대로). 105 시연 메뉴 멈춤(fork 실패·초기화 중 CARLA Signal 11)과 결정 2·3·5에서 옴
#   (1) 자식 수 상한(ulimit -u = 계정 작업 수 + 800) 뺌. Autoware 컨테이너도 uid 1000 이라 그 스레드가 같이 세어져 105 첫 진짜 회차가 fork 실패.
#       자기 다시 부르기 막음(RUNLOOP_S105B_ACTIVE, 종료 코드 3)과 flock 잠금은 그대로(103 사고의 진짜 원인 막음)
#   (2) 출발 문(GATE_DIR 을 줄 때만): Autoware 기동·인지 바꿔 끼우기까지 하고 기록기·시나리오·주행 전에 GATE_DIR/READY_<tag> 를 쓰고
#       GATE_DIR/GO_<tag> 가 생길 때까지 기다림(발표 전 미리 띄워 두기). CANCEL_<tag> 나 컨테이너 내려감·GATE_MAX 초(기본 7200)면 주행 없이 평소 순서로 내림
#   (3) 브리지 PID 를 출발 문 앞(없으면 같은 자리)에서 한 번 찾아 logs/$OUTD/bridge_<tag>.pid 에 적고, 내릴 때 그 PID 에 SIGINT
#   (4) 브리지가 스스로 끝날 때까지 BR_WAIT 초(기본 60, 이전 15) 기다린 뒤 docker stop. 브리지 강제 끊김을 줄임(결정 3)
#       브리지(1.9.0 carla_autoware.py _cleanup)는 SIGINT 에 센서·자차를 지우나 동기 모드는 직접 안 풂 -> 뒤의 i5_cleanup.py 가 클라이언트에서 끔(그대로)
# 12/2: s101_run_loop_scn.sh 사본. 바꾼 것 셋(나머지 그대로). 103 도구 사고(protected.sh 자기 호출, 1만 개 넘게 불어남)에서 옴
#   (1) 자기 다시 부르기 막음: RUNLOOP_S104_ACTIVE 가 있으면 종료 코드 3. flock 잠금으로 같은 때 두 회차 못 돎
#   (2) 자식 수 상한: ulimit -u = 지금 이 계정 작업 수 + RUNLOOP_NPROC_ADD(기본 800)
#   (3) 컨테이너 안 이름 찾기(pgrep)로 고른 PID 는 정확히 1개일 때만 그 PID 하나에 보냄. 여럿이면 안 보내고 기록만(브리지는 docker stop 이 내림)
#   호스트 쪽은 전부 띄울 때 받은 PID($!)·PID 파일로만 끔(그룹·pkill·killall 없음, s104 검사)
# 11/28: s100_run_loop_scn.sh 사본. 바꾼 것: 회차 시작 전 확인에서 AC 가 아니면 막음(11/28 결정)
#   AC 1 이 아니면 Autoware 를 안 띄우고 PW_RECHECK 초(기본 300)마다 다시 봄. PW_WAIT_MAX 초(기본 1800) 넘으면 preflight 실패(종료 코드 3)와
#   logs/$OUTD/POWERSTOP 를 남기고 멈춤. 회차 도중 빠지면 s100 판처럼 경고와 구간 전원 표시만. PW_AC_DIR 은 시험용(AC sysfs 폴더 바꿈)
# 11/28: s99_run_loop_scn.sh 사본. 바꾼 것 셋(나머지 그대로)
#   (1) 꼬리 대기: SCENE=scn 이면 마지막 구간 도착 뒤 시나리오 실행기가 스스로 끝날 때까지 SCN_TAIL 초(기본 30 = 정지 유지 15 s + 여유 15 s) 기다린 뒤 끔
#       (99c B6: 마지막 구간 목표에 선 뒤 걸린 무리가 10.3 s 만에 회차 끝으로 끊겨 'run' 으로 끝남). 구간을 새로 붙이지 않고 회차 끝만 늦춤
#   (2) 전원 감시: s100_power_watch.sh 를 띄워 logs/$OUTD/power_<tag>.csv(5 s). AC 0·power-saver 면 경고(LOG, power_warn_<tag>.txt).
#       회차 시작 전 확인·기동 확인 줄에 ac·배터리·프로필을 찍음(못 넘김 기준은 아님, 경고만)
#   (3) 끝에 s100_power_mark.py 로 구간별 전원 표시 logs/$OUTD/pw_<tag>.txt·json(AC / 배터리 / 배터리·절전). 재현성 계산에서 뺄 때 씀(logs/s100/e/repro.py --drop)
# 11/26: s98_run_loop_scn.sh 사본. 더한 것: 회차 시작 전 확인 목록(98b 실수 셋에서 옴). 결과 logs/$OUTD/preflight_<tag>.txt
#   (1) 판 이름 찍기: 지도(MAP_HOST)·도로망(XODR_HOST)·차 설정(VEH_COMPOSE)·승강장(PLATFORMS)·구간(LOOP_SEGS) sha256 앞 16자. EXPECT_LL 을 주면 Lanelet2 앞 8자가 같아야 함
#   (2) 필요한 파일 자리: 위 파일과 MAP_COMPOSE·SCN_PLAN(준 것만)이 있어야 함. LOOP_SEGS 는 구간 줄이 1개 이상
#   (3) 레이어 상태 파일: WORLD_MARK(월드를 새로 올릴 때 setup_world.sh 가 찍는 파일)를 주면 LSTATE 가 그보다 새것이어야 함(지난 월드의 상태 파일이면 안 됨)
#   하나라도 못 넘으면 toolfail_<tag>.txt 에 preflight 를 남기고 Autoware 를 안 띄우고 끝냄(종료 코드 3)
# 11/25 1e: s97_run_loop_scn.sh 사본. 바꾼 것: 노드 살아 있음 감시를 s98_alive_watch.sh 로(단계 파일 logs/$OUTD/phase_<tag>.txt 에 기동 전·기동 확인·주행 <구간> 을 적어
#   죽은 때가 기동 중인지 주행 중인지 남김, i1_aw 컨테이너 내려감도 봄, 공용 표 logs/container_deaths_s98.csv). 주행 중 죽음이면 그 회차 남은 구간은 'toolfail'(도구 실패)
# 11/24 C: 시나리오 묶음 기본을 scn_batch_s97.py(실행기 scn_run_s97.py)로. SCN_BATCH 로 바꿈
# 11/24 A1c: 계획 궤적 기준 옆 벗어남 기록기 s97_traj_dev.py 를 cw_watch 옆에 띄우고 PID 로 끔(logs/$OUTD/trajdev_<tag>.csv)
# 11/24 A1d: s96_run_loop_scn.sh 사본. 더한 것: 기동 확인(주행 보내기 전). 인지 컨테이너(pointcloud_container)가 살아 있고,
#   런치 로그에 'process has died' 가 없고, /perception/obstacle_segmentation/pointcloud 주기가 HZMIN(기본 5 Hz) 이상인지 봄.
#   결과는 logs/$OUTD/startchk_<tag>.txt 한 줄(ok 1|0). ok 0 이면 toolfail 파일에 'died startchk' 를 남겨 구간을 안 돌고 평소 순서로 내림.
#   Autoware 만 다시 띄우는 것은 부르는 쪽(integration/logs/s97/carla/run_scn.sh)이 한 번 함. 근거: docs/problem_log.md 52번, 11/24 A1d 표
# 11/21: s91_run_loop_scn.sh 사본. 바꾼 것: 기록기 s75_track.py 벽시계 상한을 TRACK_TO(기본 2400 그대로)로 (순환 3바퀴 3,200 s 넘음)
# 11/19: s93b_run_loop_scn.sh 사본. 바꾼 것: (1) 시설 점 지움 스크립트를 FACSWAP 로 고름(기본 s85_fac_swap.sh = 93b 와 같음, 크기 라벨 판은 FACSWAP=s91_fac_swap_lbl.sh) (2) 출력 폴더 기본 OUTD s91
# 11/18: s93_run_loop_scn.sh 사본. 바꾼 것
#   (1) 시설 다각형 기본 POLYS = s93b_facility_polygons_v414.json(셔틀 정류장 구조물 다각형 모두 뺌, 레이어 v4.14)
#   (2) 시나리오 묶음 scn_batch_s93b.py(실행기 scn_run_s93b.py: 차 다리 노선 좌표, 셔틀 정지 중 1 m 앞 기다림)
#   (3) 노드 살아 있음 감시 s93b_alive_watch.sh: 런치 로그에 'process has died' 가 나오면 logs/$OUTD/toolfail_<tag>.txt 를 남기고
#       지금 구간 목표 넣기를 끊고 남은 구간을 안 돌고 평소 순서로 내림(다시 띄우기 안 함). 그 회차 시나리오는 평가에서 '도구 실패'
#   (4) 출력 폴더 기본 logs/s93b
# 11/17 11/17: s92_run_loop_scn.sh 사본. 바꾼 것
#   (1) 스프린터 기본 VEH_COMPOSE = s90e_sprinter_brmap.override.yaml(s90f_run_loop.sh 기본과 같음, 새 브레이크 지도)
#   (2) 시설 다각형 기본 POLYS = s93_facility_polygons_v413.json(도서관 북문 쉘터 줄임), 요약 xodr 기본 v3.21
#   (3) scn_batch.py 에 --defs ${SCN_DEFS:-perception/scenarios/scenarios_v2.json}
#   (4) 횡단보도 처리 시간·궤적 주기 기록 perception/tools/s93_cw_watch.py 를 객체 기록과 같이 띄우고 PID 로 끔(logs/$OUTD/cw_<tag>.csv)
# 11/16 11/16: s90d_run_loop_pf2.sh 사본. 바꾼 것(인지 시나리오 회차용, 11/17 에서 처음 씀)
#   (1) 장면 SCENE=scn: perception/scenarios/scn_batch.py 를 장면 스크립트 자리에서 띄움(SCN_PLAN=계획 파일, SCN_START_SEG·SCN_START_S=자차 출발 자리, 기본 1·0)
#       출력 logs/$OUTD/scn_<tag>/(틱 CSV·runs.jsonl·plan·eval). LOOP_SEGS 는 scn_batch.py --plan-only --segs-out 으로 미리 만든 여러 바퀴 파일을 줌
#   (2) 객체 기록 s90c_obj_log.py 를 --hz ${OBJHZ:-10}(이전 2) 로. 첫 검출 거리를 15 km/h 에서 약 0.4 m 칸으로 보려고
#   (3) 출력 폴더 logs/s90d -> logs/${OUTD:-s91}(객체 기록·요약·멈춤 요약)
#   (4) SPEED_KMH=10 이면 Autoware 가 뜬 뒤 /planning/scenario_planning/max_velocity_default(autoware_internal_planning_msgs/msg/VelocityLimit, 1.9.0 이미지
#       external_velocity_limit_selector.launch.xml 기본 입력)에 2.78 m/s 를 냄. 기본 15 km/h 는 autoware_launch common.param.yaml max_vel 4.17
#   (5) 회차 끝 멈춤 요약을 s92_stop_summary.py(OUTD 폴더)로
#   권장: STOPSEC=60(시나리오 정지 유지 15 s + 보행자 대기 동안 구간 감시가 끊지 않게)
# 11/15 11/15 4c: s90d_run_loop_pf.sh 사본. 구간 감시만 s90d_seg_watch.py(ONROAD_POLY = 판·넓힌 면 다각형 json, 그 안이면 차로 밖으로 안 셈)
# 11/15 11/15: s89_run_loop_pf.sh 사본. 바꾼 것: 출력 logs/s90d, 요약 xodr 기본 v3.15, 멈춤 요약 s90d_stop_summary.py. 시설 다각형 기본은 그대로 v48(POLYS 로 바꿈)
# 11/15 11/15: s89_run_loop.sh 사본, 객체 기록 노드만 s90c_obj_log.py(계획 모듈별 까닭 planning_factors 더함). s90c_run_loop_pf.sh 와 같은 방식
# 11/15 11/15: s90b_run_loop.sh 사본. 바꾼 것: 요약·객체 기록 출력 logs/s90c, 요약 xodr 기본 v3.12. 지도는 MAP_COMPOSE=integration/config/s90c_v312_map.override.yaml MAP_PATH=/home/aw/s90c_maps/OpenDriveMap
# 11/14 11/14: s90a_run_loop.sh 사본. 바꾼 것: 시설 다각형 기본 POLYS=s90b_facility_polygons_v46.json(레이어 v4.6 고정 꾸밈 물체 전부 + v44), 목표 넣기 s90b_ps_goal.sh(경로 기능 준비 기다림·다시 넣기),
#   clustering 이면 객체 기록(perception/tools/s90b_obj_log.py -> logs/s90c/objlog_<tag>.csv, 2Hz) 켜고 PID 로 끔, 회차 끝에 멈춤 요약(s90b_stop_summary.py -> logs/s90c/stops_<tag>.json),
#   요약 출력 logs/s90c, 요약 xodr 기본 v3.11. 지도는 MAP_COMPOSE=integration/config/s90b_v311_map.override.yaml MAP_PATH=/home/aw/s90b_maps/OpenDriveMap
# 11/14 11/14: s88b_run_loop.sh 사본. 바꾼 것: 시설 다각형 기본 POLYS=s90a_facility_polygons_v44.json(레이어 v4.4·v4.5 같음), 요약 출력 logs/s90a, 요약 xodr 기본 v3.10. 지도는 MAP_COMPOSE=integration/config/s90a_v310_map.override.yaml MAP_PATH=/home/aw/s90a_maps/OpenDriveMap
# 11/14 11/14: s87_run_loop.sh 사본. 바꾼 것: 시설 다각형 기본 POLYS=s88_facility_polygons_v43.json(레이어 v4.3), 요약 출력 logs/s88b, 요약 xodr 기본 v3.8. 지도는 MAP_COMPOSE=integration/config/s88b_v38_map.override.yaml MAP_PATH=/home/aw/s88b_maps/OpenDriveMap
# 11/13 11/13: s85_run_loop.sh 사본. 바꾼 것: 시설 다각형 기본 POLYS=s87_facility_polygons_v42.json(레이어 v4.2 정문·후문 부스 포함), 요약 출력 logs/s87, 요약 xodr 기본 v3.7. 지도는 MAP_COMPOSE=integration/config/s87_v37_map.override.yaml MAP_PATH=/home/aw/s87_maps/OpenDriveMap
# 11/13 11/13: s82_run_loop.sh 사본(도로망 v3.5·Lanelet2 v3.3g·레이어 v4 판). 바꾼 것
#   (1) 스프린터 기본 PLATFORMS = shuttle_platforms_v33g_r1_sprinter.yaml, 한 목표 기본 = 그 파일 lib_north 뒷축 목표(바깥 차로)
#   (2) 시설 점 지움을 perception/tools/s85_fac_swap.sh 로, 시설 다각형 기본 POLYS=s87_facility_polygons_v42.json(레이어 v4 정류장 + v33g 시설)
#   (3) 요약 출력 logs/s85, 요약에 적는 xodr = XODR_HOST(기본 map/maps/v37/cbnu_campus_v37.xodr)
#   지도·월드는 따로: CARLA 월드는 load_campus_world.py --xodr <v3.5>, Autoware 지도는 MAP_COMPOSE=integration/config/s85_v35_map.override.yaml MAP_PATH=/home/aw/s85_maps/OpenDriveMap
# 11/11 11/11: s80_run_loop.sh 사본. 바꾼 것
#   (1) 객체 bag(OBJBAG): 지면 뺀 점군·클러스터(점 들어 있음)를 빼고 객체 토픽만(클러스터 객체·검출·추적·최종·정답·자세) + /clock + 인지 노드 debug/processing_time_ms
#       (처리 시간 토픽은 컨테이너가 뜬 뒤 topic list 에서 /perception 아래 processing_time_ms 로 찾음, 로그에 적음)
#   (2) 회차 목록 구간 감시를 s82_seg_watch.py 로(바퀴 이탈 10초 + 목표 5m 밖 정지 30초). 끊기거나 2배 넘긴 구간은 까닭을 적고
#       정지 모드(change_to_stop)로 바꾸고 경로를 지운 뒤(clear_route) 다음 구간으로(다음 구간 스크립트가 다시 자율로 바꿈) 감(s80 은 회차를 멈춤). 끊긴 구간 목록은 i5_run_<tag>.cut 에 한 줄씩
#   (3) 자동 요약 출력 폴더 logs/s82
#   (4) 객체 bag 에 조향 bag 토픽(control_cmd·steering_status·velocity_status)을 합침. STEERBAG=1 과 같이 쓰지 말 것:
#       ros2 bag record 두 개가 같은 노드 이름 /rosbag2_recorder 라 duplicated_node_checker 가 ERROR -> 자율 모드가 안 열림(11/11 첫 회차 s82loop_cl 에서 확인)
# 11/09: s77_run_loop.sh 사본. 바꾼 것: 스프린터 기본 PLATFORMS 를 v3.3e 판으로, 회차 끝에 자동 요약(s80_run_summary.py)을 붙임
#   LOOP_SEGS 회차면 integration/logs/s82/sum_<tag>.json·.txt(구간 도착·시간, 충돌, 바퀴 이탈 틱·초·자리, 정지 오차, 최대 감속·-3 m/s2 넘는 감속 횟수·자리,
#   실시간 배율, 인지 처리 시간 기록 여부, 쓴 지도·차량·설정 파일 해시). 지도 파일은 MAP_HOST(호스트 경로, 없으면 안 적음)
# 11/04: s75_run_loop.sh 사본. GOAL_OVR=<x,y,yaw,qz,qw>(지도 좌표) 로 한 목표 회차의 목표를 덮음(스프린터 문 기준 목표),
#   PLATFORMS=<승강장 yaml> 이면 문 구역 장면(ped_tool)이 그 파일의 문 자리를 씀
#   VEHICLE=sprinter|prius(기본 sprinter, 11/04). sprinter 면 VEHICLE_TYPE·VEH_COMPOSE·SMAP·GTARGS·PLATFORMS 와 한 목표 기본(북문, 스프린터 문 기준)을 채움(따로 준 값이 먼저)
#   VEHICLE=prius 면 이 블록을 건너뛰어 s75_run_loop.sh 와 같음(프리우스, sample_vehicle)
# 11/03: s74_run_loop.sh 사본. 바꾼 것(LOOP_SEGS 쓸 때만):
#   (1) 회차 목록 11번째 열 = 그 구간 예상 시간(초, 플래닝 시뮬레이터 값). 구간 제한 시간 = 2배(없으면 SEG_TO, 기본 700)
#   (2) 헤맴 막기: s75_offroad_watch.py 가 바퀴 이탈이 시뮬 10초(OFFSEC) 넘게 이어지면 그 구간 스크립트를 끄고 회차를 끊음(i5_run_<tag>.cut 에 까닭)
#   (4) 매 틱 기록을 s75_track.py(s4_track.py + 조향 명령·앞바퀴 실제 각·z·pitch·roll)로, 제한 2400초
#   (3) STEERBAG=1 이면 조향 bag(logs/s75/steerbag_<tag>: 명령 control_cmd, 실제 steering_status, 자세, 속도) 을 남김(고화질 다시 찍기·조향 비교용)
# 11/03: s59_run.sh 사본. SPAWN_OVR=<x,y,z,roll,pitch,yaw>(CARLA 좌표) 로 출발 자리를 덮고, LOOP_SEGS=<회차 목록>(s74_ps_run 과 같은 꼴: tag goal WP init)
#   을 주면 한 목표(i63_drive.sh) 대신 목록 구간을 차례로 달림(s73_ps_goal.sh, 컨테이너 i1_aw, 도착 = routing state 3). 안 주면 s59_run.sh 와 같음
# 10/23 인지 모드 clustering(기본 car·all 은 그대로): mode 에 clustering 을 주면 Autoware LiDAR 클러스터링(검출·추적·예측)이 객체 토픽을 냄
#   (s59_aw_up.sh 에 PERCEPTION=clustering). gt_objects2 는 차 시점으로 돌되 비교용 /perception/gt/objects 에만 냄. 빈 목록 노드 끄기는 건너뜀
#   clustering 이면 객체 bag(logs/s67/objbag_<tag>: 지면 뺀 점군·클러스터·검출·추적·최종 객체·정답 비교 토픽·자세)을 자동으로 남김. OBJBAG=1 이면 다른 모드도 남김
#   10/23: clustering 이면 정류장 시설 점 지움(perception/tools/s67_fac_swap.sh)을 기본으로 켬. FACCROP=0 이면 10/23 과 같음
#   10/25 4단계 판정: clustering 이면 센서 파일 기본을 sensor_mapping_nocam_pps545k.yaml(54.5만 점/s)로. car·all 은 그대로 30만. SMAP 을 주면 그것
#   10/25 2단계 판정: 모든 모드(car·all·clustering) 센서 파일 기본을 sensor_mapping_nocam_pps545k.yaml 로 통일. 30만은 SMAP=sensor_mapping_nocam.yaml
#   10/25 4단계: RAIN=0|1|2(기본 0 맑음). 1 = 비1 9mm/h, 2 = 비2 25mm/h(근거 integration/docs/s70_report.md 4단계, Goodin et al. 2019)
#     car 모드: 정답 노드 범위를 모델 최대 거리로 줄임(비1 --veh-range 21.8, 비2 --ped-range 16.2 --veh-range 16.2, 콘 12.5 그대로), --miss-prob 0(오프라인에서 범위 안 추가 놓침 0)
#     clustering 모드: 지움 노드에 RAIN_RATE(9|25)·RAIN_SEED(기본 0)를 넘겨 점군 열화(s67_fac_swap.sh). all(다 보기)은 비와 무관해 그대로
#     CARLA 날씨는 바꾸지 않음(0.9.15 LiDAR 속성에 날씨 연결이 없음)
#   TOPLOG=1 이면 컨테이너 안 top(5초)을 logs/s67/top_<tag>.txt 로. STALL=<초> 는 정지 감시 시간(기본 90)
# 10/23: LSTATE 를 주면 상태 파일의 레이어 판(layer_set, place_campus_layers_s66.py)과 액터 수를 로그에 한 줄 남김. 안 주면 전과 같음
# 10/23 선택(기본 꺼짐, 안 주면 10/14 와 같음): SPEED_BUMP=1 이면 경로 넣기 전에 load_speed_bump_plugin.sh(방지턱 모듈, v3.2 지도용),
#   PAIR_GOAL=1 이면 목표를 북문 대신 i62_route.py 의 쌍 목표로(30쌍과 같음). MAP_COMPOSE·MAP_PATH 는 s59_aw_up.sh 로 넘어감
# 10/14 사본: 로그 logs/s59, 센서 파일 SMAP(s59_aw_up.sh), gt_objects2 추가 인자 GTARGS, LiDAR bag 은 기준 센서 기록용으로 그대로
# 10/14 한 회차(i63_run.sh 사본에서 바꿈): 정답 객체를 gt_objects2.py(P1b, --mode)로, 장면 스크립트·추적 카메라·LiDAR bag 을 더함,
# 목표를 노선 파일 2판 북문 뒷축 목표로(pilot_route_r2 -> shuttle_platforms_v31_r1 lib_north base_link_goal). 프로세스는 PID 로 끈다
# 사용: s58_run.sh <tag> <쌍> <mode car|all> <scene ped|door|obst|cone|pcar|none> [cam 0|1] [bag 0|1]
# --- s104 0단계 막음(103 도구 사고): 자기 다시 부르기·같은 때 두 개·자식 수 ---
if [ -n "$RUNLOOP_S106_ACTIVE" ]; then echo "run_loop s106: 자기 다시 부르기 막음(부른 PID $RUNLOOP_S106_ACTIVE)" >&2; exit 3; fi
export RUNLOOP_S106_ACTIVE=$$
exec 8> "${XDG_RUNTIME_DIR:-/tmp}/s106_run_loop.lock"
flock -n 8 || { echo "run_loop s106: 다른 회차가 도는 중(잠금)" >&2; exit 3; }
# 12/4: 자식 수 상한(ulimit -u) 뺌. 원래 줄: _n=$(ps -u "$(id -u)" -L --no-headers | wc -l); ulimit -u $((_n+${RUNLOOP_NPROC_ADD:-800})) 2>/dev/null
# --- 막음 끝 ---
TAG=$1; PAIR=$2; MODE=$3; SCENE=$4; CAM=${5:-0}; BAG=${6:-0}
C=~/campus_mobility_sim; I=$C/integration; T=$I/docs/tools; SC=$I/scenario; P=$C/perception; LS=$I/logs/s59
PY=$C/.venv-carla/bin/python; LOG=$I/logs/i5_run_$TAG.log; : > $LOG; S='source /opt/autoware/setup.bash;'
VEHICLE=${VEHICLE:-sprinter}
if [ "$VEHICLE" = sprinter ]; then
  export VEHICLE_TYPE=${VEHICLE_TYPE:-vehicle.mercedes.sprinter}
  export VEH_COMPOSE=${VEH_COMPOSE:-$C/integration/config/s90e_sprinter_brmap.override.yaml}
  SMAP=${SMAP:-s74_sensor_mapping_van_pick.yaml}
  GTARGS=${GTARGS:---lidar=-0.229,0.0,2.130}
  PLATFORMS=${PLATFORMS:-$C/map/data/shuttle_platforms_v33g_r1_sprinter.yaml}
  [ -z "$GOAL_OVR" ] && [ "$PAIR_GOAL" != 1 ] && GOAL_OVR=654.066,681.836,-35.52,-0.304989,0.952356
fi
OUTD=${OUTD:-s91}; PF=$I/logs/$OUTD/preflight_$TAG.txt; mkdir -p $I/logs/$OUTD; : > $PF; PFBAD=0
pf() { echo "$*" >> $PF; }
h16() { [ -f "$1" ] && sha256sum "$1" | cut -c1-16 || echo "없음"; }
for v in MAP_HOST XODR_HOST VEH_COMPOSE PLATFORMS MAP_COMPOSE LOOP_SEGS SCN_PLAN; do f=${!v}; [ -z "$f" ] && { pf "$v 안 줌"; continue; }
  if [ -f "$f" ]; then pf "$v $(h16 $f) $f"; else pf "BAD $v 파일 없음 $f"; PFBAD=1; fi; done
if [ -n "$LOOP_SEGS" ] && [ -f "$LOOP_SEGS" ]; then n=$(grep -cv '^\s*\(#\|$\)' $LOOP_SEGS); pf "LOOP_SEGS 구간 $n"; [ $n -lt 1 ] && { pf "BAD 구간 0"; PFBAD=1; }; fi
if [ -n "$EXPECT_LL" ]; then got=$(h16 $MAP_HOST | cut -c1-8); [ "$got" = "$EXPECT_LL" ] && pf "Lanelet2 판 맞음 $got" || { pf "BAD Lanelet2 $got != $EXPECT_LL"; PFBAD=1; }; fi
if [ -n "$WORLD_MARK" ]; then
  if [ ! -f "$LSTATE" ]; then pf "BAD 레이어 상태 파일 없음 $LSTATE"; PFBAD=1
  elif [ "$LSTATE" -nt "$WORLD_MARK" ]; then pf "레이어 상태 파일 이번 월드 것 $(stat -c %y $LSTATE | cut -c12-19) > 월드 $(stat -c %y $WORLD_MARK | cut -c12-19)"
  else pf "BAD 레이어 상태 파일이 지난 월드 것"; PFBAD=1; fi; fi
pwnow() { echo "ac $(cat ${PW_AC_DIR:-/sys/class/power_supply/A*}/online 2>/dev/null | head -1) bat $(cat /sys/class/power_supply/BAT*/capacity 2>/dev/null | head -1) $(cat /sys/class/power_supply/BAT*/status 2>/dev/null | head -1) profile $(timeout 3 powerprofilesctl get 2>/dev/null)"; }   # 11/28
PWNOW=$(pwnow); pf "전원 $PWNOW"; PWT0=$(date +%s)
[ "${PW_ALLOW_BAT:-0}" = 1 ] && [ "${PWNOW#ac 1 }" = "$PWNOW" ] && { pf "$(date +%T) 배터리 허용(PW_ALLOW_BAT=1, 12/13 결정)으로 AC 아니어도 이어 감($PWNOW)"; echo "$(date +%T) preflight 배터리 허용 $PWNOW" >> $LOG; }   # 12/14
while [ $PFBAD = 0 ] && [ "${PW_ALLOW_BAT:-0}" != 1 ] && [ "${PWNOW#ac 1 }" = "$PWNOW" ]; do   # 11/28: AC 아니면 새 회차 안 띄움. 12/14: PW_ALLOW_BAT=1 이면 안 막음
  if [ $(( $(date +%s) - PWT0 )) -ge ${PW_WAIT_MAX:-1800} ]; then pf "BAD AC 아님 $(( ($(date +%s) - PWT0) / 60 ))분, 멈춤($PWNOW)"; PFBAD=1
    echo "$(date '+%F %T') $TAG AC 아님 $PWNOW" >> $I/logs/$OUTD/POWERSTOP; break; fi
  pf "$(date +%T) AC 아님($PWNOW) -> ${PW_RECHECK:-300} s 뒤 다시 봄"; echo "$(date +%T) preflight AC 아님, 기다림($PWNOW)" >> $LOG
  sleep ${PW_RECHECK:-300}; PWNOW=$(pwnow)
done
[ $PFBAD = 0 ] && [ $(( $(date +%s) - PWT0 )) -gt 1 ] && pf "$(date +%T) AC 연결 확인($PWNOW), 이어 감"
pf "판 이름 ${RUN_VER:-안 줌}"; pf "preflight ok $((1-PFBAD))"
if [ $PFBAD = 1 ]; then echo "preflight $(date +%T)" > $I/logs/$OUTD/toolfail_$TAG.txt; echo "preflight 실패 $PF" | tee -a $LOG; exit 3; fi
mkdir -p $LS
GTMODE=$MODE; GTTOPIC=""
SMAP0=sensor_mapping_nocam_pps545k.yaml  # 10/25: 30만(sensor_mapping_nocam.yaml)에서 바꿈
case "${RAIN:-0}" in
  1) RAINGT="--veh-range 21.8 --miss-prob 0 --seed ${RAIN_SEED:-0}"; export RAIN_RATE=9 RAIN_SEED=${RAIN_SEED:-0};;
  2) RAINGT="--ped-range 16.2 --veh-range 16.2 --miss-prob 0 --seed ${RAIN_SEED:-0}"; export RAIN_RATE=25 RAIN_SEED=${RAIN_SEED:-0};;
  *) RAINGT=""; unset RAIN_RATE;;
esac
[ "$MODE" = car ] && [ -n "$RAINGT" ] && GTARGS="$GTARGS $RAINGT"
if [ "$MODE" = clustering ]; then SMAP0=sensor_mapping_nocam_pps545k.yaml; GTMODE=car; GTTOPIC="--topic /perception/gt/objects"; export PERCEPTION=clustering; OBJBAG=1; fi
[ "$OBJBAG$TOPLOG" ] && mkdir -p $I/logs/s67
eval "$($PY $T/i62_route.py $PAIR)"
[ -n "$SPAWN_OVR" ] && SPAWN=$SPAWN_OVR
# 북문 뒷축 목표(노선 파일 2판). i62_route.py 의 목표(표지 = 뒷축)보다 1.345m 뒤
GX=656.162; GY=684.456; GYAW=-35.52; QZ=-0.304989; QW=0.952356
[ "$PAIR_GOAL" = 1 ] && eval "$($PY $T/i62_route.py $PAIR)"
[ -n "$GOAL_OVR" ] && IFS=, read GX GY GYAW QZ QW <<< "$GOAL_OVR"
echo "$(date +%T) speed_bump [${SPEED_BUMP:-0}] pair_goal [${PAIR_GOAL:-0}] map [${MAP_PATH:-OpenDriveMap 기본}]" >> $LOG
echo "$(date +%T) vehicle $VEHICLE type [${VEHICLE_TYPE:-기본 프리우스}] goal_ovr [${GOAL_OVR:-}] platforms [${PLATFORMS:-}]" >> $LOG
echo "$(date +%T) smap ${SMAP:-$SMAP0} gtargs [$GTARGS] pair $PAIR mode $MODE scene $SCENE cam $CAM bag $BAG spawn $SPAWN goal $GX $GY $GYAW rain ${RAIN:-0} (pilot_route_r2 lib_north base_link_goal)" >> $LOG
[ -n "$LSTATE" ] && echo "$(date +%T) layer_set $($PY -c "import json,sys;d=json.load(open(sys.argv[1]));print(d.get('layer_set','판 없음(10/23 전 상태 파일)'),len(d['actors']))" $LSTATE) ($LSTATE)" >> $LOG
$PY $T/i5_cleanup.py >> $LOG 2>&1
$PY $T/i5_marker.py place $I/logs/i5_marker_$TAG.json >> $LOG 2>&1
[ -n "$LSTATE" ] && $PY $T/s4_layers.py mark $LSTATE $I/logs/s4_layers_mark_$TAG.json >> $LOG 2>&1
SMAP=${SMAP:-$SMAP0} bash $T/s59_aw_up.sh $TAG 0.05 $SPAWN &
for i in $(seq 1 60); do docker ps --format '{{.Names}}' | grep -q i1_aw && break; sleep 2; done
echo "$(date +%T) container up" >> $LOG
sleep 8
docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/i3_tools/i3_gt_localizer.py > /home/aw/i4_logs/i5_gt_$TAG.log 2>&1"
docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/gt_perception/gt_objects/gt_objects2.py --mode $GTMODE $GTTOPIC $GTARGS --log /home/aw/gt_logs/s59_obj_$TAG.csv > /home/aw/i4_logs/s59/gtobj_$TAG.log 2>&1"
for i in $(seq 1 90); do grep -q "^pub 1 " $I/logs/i5_gt_$TAG.log 2>/dev/null && break; sleep 3; done
echo "$(date +%T) gt: $(grep -E '^ego |^pub 1 ' $I/logs/i5_gt_$TAG.log | tr '\n' ' ')" >> $LOG
$PY $T/i5_marker.py check $I/logs/i5_marker_$TAG.json >> $LOG 2>&1
[ -n "$LSTATE" ] && $PY $T/s4_layers.py check $LSTATE $I/logs/s4_layers_mark_$TAG.json >> $LOG 2>&1
# empty_objects_publisher 를 PID 로 끈다(컨테이너 안 pgrep 은 대괄호 패턴)
if [ "$MODE" != clustering ]; then
for i in $(seq 1 30); do EPS=$(docker exec i1_aw pgrep -f '[e]mpty_objects_publisher'); EP=$(echo "$EPS" | head -1); [ -n "$EP" ] && break; sleep 2; done
if [ "$(echo "$EPS" | grep -c .)" = 1 ]; then docker exec i1_aw kill $EP; else echo "$(date +%T) empty_objects_publisher 찾은 PID $(echo $EPS) 가 1개가 아니라 안 끔(s104 규칙)" >> $LOG; fi; sleep 2   # s104: 컨테이너 안에서 정확히 1개일 때만 그 PID 하나
echo "$(date +%T) empty_objects_publisher pid $EP killed, left: $(docker exec i1_aw pgrep -fc '[e]mpty_objects_publisher')" >> $LOG
else
echo "$(date +%T) clustering: empty_objects_publisher $(docker exec i1_aw pgrep -fc '[e]mpty_objects_publisher') (0 이어야 함), euclidean $(docker exec i1_aw bash -c "$S ros2 node list 2>/dev/null" | grep -c euclidean)" >> $LOG
# 10/23: clustering 은 정류장 시설 점 지움을 기본으로 켬(FACCROP=0 이면 끔, 비교용). 실행 중 클러스터 컴포넌트 입력을 바꿔 끼움
if [ "${FACCROP:-1}" = 1 ]; then
  POLYS=${POLYS:-s93b_facility_polygons_v414.json} bash $P/tools/${FACSWAP:-s85_fac_swap.sh} $TAG > /dev/null 2>&1; echo "$(date +%T) faccrop on: $(grep -E '^Loaded|^Unloaded|못 찾음' $I/logs/s67/fac_swap_$TAG.log | tr '\n' ' ')" >> $LOG
else
  echo "$(date +%T) faccrop off (FACCROP=0)" >> $LOG
fi
fi
if [ "$SPEED_BUMP" = 1 ]; then
  bash $T/load_speed_bump_plugin.sh i1_aw > $LS/speed_bump_$TAG.log 2>&1; echo "$(date +%T) $(tail -1 $LS/speed_bump_$TAG.log)" >> $LOG
fi
mkdir -p $I/logs/${OUTD:-s91}
if [ "${SPEED_KMH:-15}" = 10 ]; then   # 11/16: 셔틀 속도 10 km/h(외부 속도 제한, 실행 중 값). 11/17 첫 회차에서 max_velocity 출력으로 확인
  docker exec -u 1000:1000 -d i1_aw bash -c "$S ros2 topic pub -t 5 -r 1 --qos-durability transient_local --qos-reliability reliable /planning/scenario_planning/max_velocity_default autoware_internal_planning_msgs/msg/VelocityLimit '{max_velocity: 2.78, sender: s92_scn}' > /home/aw/i4_logs/${OUTD:-s91}/vlimit_$TAG.log 2>&1"
  echo "$(date +%T) speed 10 km/h: max_velocity_default 2.78 냄(vlimit_$TAG.log)" >> $LOG
fi
BRF=$I/logs/${OUTD:-s91}/bridge_$TAG.pid; rm -f $BRF   # 12/4 (3) 브리지 PID 기록
BRS=$(docker exec i1_aw pgrep -f "[a]utoware_carla_interface/lib/autoware_carla_interface/autoware_carla_interface")
if [ "$(echo "$BRS" | grep -c .)" = 1 ]; then echo $BRS > $BRF; echo "$(date +%T) bridge pid $BRS 기록 $BRF" >> $LOG; else echo "$(date +%T) bridge 찾은 PID [$(echo $BRS)] 가 1개가 아니라 기록 안 함" >> $LOG; fi
if [ "$OBJBAG" = 1 ]; then   # 12/5: objbag 처리 시간 토픽 찾기(약 2 s)를 출발 문 앞으로(주행 전에 하는 읽기뿐)
  PTT=$(docker exec -u 1000:1000 i1_aw bash -c "$S timeout 15 ros2 topic list" 2>/dev/null | grep '^/perception/.*processing_time_ms$' | tr '\n' ' ')
  echo "$(date +%T) objbag ptime topics [$PTT]" >> $LOG
fi
FAIL=$I/logs/${OUTD:-s91}/toolfail_$TAG.txt; rm -f $FAIL   # 12/5: 도구 실패 파일·기동 확인을 출발 문 앞으로
PHF=$I/logs/${OUTD:-s91}/phase_$TAG.txt; echo "기동 중 $(date +%T)" > $PHF
bash $T/s98_alive_watch.sh $I/logs/i5_launch_$TAG.log $FAIL $PHF $TAG & AWP=$!; echo "$(date +%T) alive_watch pid $AWP" >> $LOG
PWC=$I/logs/${OUTD:-s91}/power_$TAG.csv; PWW=$I/logs/${OUTD:-s91}/power_warn_$TAG.txt; rm -f $PWC $PWW   # 11/28 전원 감시
RUNDATE=$(date +%F); bash $T/s100_power_watch.sh $PWC $LOG $PWW ${PW_SEC:-5} & PWP=$!; echo "$(date +%T) power_watch pid $PWP" >> $LOG
# 11/24 A1d 기동 확인
STK=$I/logs/${OUTD:-s91}/startchk_$TAG.txt; rm -f $STK; HZMIN=${HZMIN:-5}; sleep ${STK_WAIT:-10}
PCA=$(docker exec i1_aw pgrep -fc '[_]_node:=pointcloud_container' 2>/dev/null)
HZ=$(docker exec -u 1000:1000 i1_aw bash -c "$S timeout 15 ros2 topic hz /perception/obstacle_segmentation/pointcloud" 2>/dev/null | grep -o 'average rate: [0-9.]*' | tail -1 | grep -o '[0-9.]*$')
DIED=$(grep -c 'process has died' $I/logs/i5_launch_$TAG.log)
OK=1; [ "${PCA:-0}" -ge 1 ] || OK=0; [ "$DIED" = 0 ] || OK=0; awk "BEGIN{exit !(${HZ:-0} >= $HZMIN)}" || OK=0
echo "time $(date +%T) pointcloud_container ${PCA:-0} died_lines $DIED hz ${HZ:-none} hzmin $HZMIN avail_MiB $(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo) ok $OK $(pwnow)" > $STK
case "$(pwnow)" in "ac 1 "*) ;; *) echo "$(date +%T) 경고 기동 확인 때 AC 아님($(pwnow))" >> $LOG;; esac
echo "$(date +%T) startchk $(cat $STK)" >> $LOG
[ $OK = 1 ] || { [ -s $FAIL ] || echo "died startchk(기동 확인 실패) $(cat $STK)" > $FAIL; }
GATE_CANCEL=0; GT=${GATE_TAG:-$TAG}   # 12/5: 출발 문 파일 이름(다시 띄운 ${TAG}r 도 메뉴가 아는 이름으로 READY)
if [ -n "$GATE_DIR" ] && [ -s $FAIL ]; then echo "$(date +%T) gate 건너뜀: 출발 전 확인 실패($(head -c 120 $FAIL))" >> $LOG; fi   # 12/5: READY 안 씀 -> run_scn 이 Autoware 만 다시 띄워 그쪽이 READY
if [ -n "$GATE_DIR" ] && [ ! -s $FAIL ]; then   # 12/4 (2) 출발 문. 12/5: 기동 확인 뒤에 둠
  mkdir -p $GATE_DIR; rm -f $GATE_DIR/GO_$GT $GATE_DIR/CANCEL_$GT
  echo "time $(date +%T) avail_MiB $(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)" > $GATE_DIR/READY_$GT; echo "$(date +%T) gate READY $GT, GO 기다림" >> $LOG
  echo "출발 기다림 $(date +%T)" > $PHF; gt0=$(date +%s)
  while [ ! -f $GATE_DIR/GO_$GT ]; do
    [ -f $GATE_DIR/CANCEL_$GT ] && { GATE_CANCEL=1; echo "$(date +%T) gate CANCEL" >> $LOG; break; }
    [ -s $FAIL ] && { GATE_CANCEL=4; echo "$(date +%T) gate: 출발 기다리는 중 도구 실패($(head -c 120 $FAIL))" >> $LOG; break; }   # 12/5
    docker ps --format '{{.Names}}' | grep -q '^i1_aw$' || { GATE_CANCEL=2; echo "$(date +%T) gate: 컨테이너 내려감" >> $LOG; break; }
    [ $(( $(date +%s) - gt0 )) -ge ${GATE_MAX:-7200} ] && { GATE_CANCEL=3; echo "$(date +%T) gate GATE_MAX 지남" >> $LOG; break; }
    sleep 1
  done
  echo "$(date +%T) gate 끝 cancel $GATE_CANCEL, 기다린 $(( $(date +%s) - gt0 ))s" >> $LOG; echo "$(date +%T) $GATE_CANCEL" > $GATE_DIR/GONE_$GT
fi
case $GATE_CANCEL in 1) echo "cancel gate(시연 취소, 주행 안 함)" > $FAIL;; 2) echo "died gate(출발 기다리는 중 컨테이너 내려감)" > $FAIL;; 3) echo "cancel gate GATE_MAX" > $FAIL;; 4) ;; esac   # 12/4 (2)   # 12/5: 4 는 alive_watch 가 이미 적음
[ -n "$GATE_DIR" ] && [ ! -s $FAIL ] && echo "주행 준비 $(date +%T)" > $PHF
$PY $T/s75_track.py $I/logs/i5_track_$TAG.csv ${TRACK_TO:-2400} > $I/logs/i5_track_$TAG.log 2>&1 & TR=$!
SCN=""
case $SCENE in
  ped)  $PY $SC/dart_out.py $LS/scn_$TAG.csv --road 1415 --s 45 --trigger 20 > $LS/scn_$TAG.log 2>&1 & SCN=$! ;;
  door) $PY $SC/ped_tool.py ${PLATFORMS:+--platforms $PLATFORMS} $SC/door_lib_north.yaml --log $LS/scn_$TAG.csv --timeout 1500 > $LS/scn_$TAG.log 2>&1 & SCN=$! ;;
  obst) $PY $SC/obstacles.py $LS/scn_$TAG.csv --road 1415 --car-s 55 --cone-s 30 > $LS/scn_$TAG.log 2>&1 & SCN=$! ;;
  cone) $PY $SC/obstacles.py $LS/scn_$TAG.csv --road 1415 --car-s 55 --cone-s 30 --no-car > $LS/scn_$TAG.log 2>&1 & SCN=$! ;;
  scn)  mkdir -p $I/logs/${OUTD:-s91}/scn_$TAG; $PY $C/perception/scenarios/${SCN_BATCH:-scn_batch_s97.py} --defs ${SCN_DEFS:-$C/perception/scenarios/scenarios_v2.json} --plan $SCN_PLAN --out $I/logs/${OUTD:-s91}/scn_$TAG --tag $TAG --speed ${SPEED_KMH:-15} --start-seg ${SCN_START_SEG:-1} --start-s ${SCN_START_S:-0} --objlog $I/logs/${OUTD:-s91}/objlog_$TAG.csv --python $PY > $LS/scn_$TAG.log 2>&1 & SCN=$! ;;
  pcar) $PY $SC/obstacles.py $LS/scn_$TAG.csv --road 1415 --car-s 55 --cone-s 30 --no-cone > $LS/scn_$TAG.log 2>&1 & SCN=$! ;;
esac
CP=""; [ "$CAM" = 1 ] && { $PY $SC/chase_cam.py $LS/cam_$TAG > $LS/cam_$TAG.log 2>&1 & CP=$!; }
if [ "$BAG" = 1 ]; then
  docker exec -u 1000:1000 -d i1_aw bash -c "$S ros2 bag record -o /home/aw/i4_logs/s59/bag_$TAG /sensing/lidar/top/pointcloud_before_sync /perception/obstacle_segmentation/pointcloud /tf_static /localization/kinematic_state > /home/aw/i4_logs/s59/bag_$TAG.log 2>&1 & echo \$! > /home/aw/i4_logs/s59/bag_$TAG.pid; wait"
fi
if [ "$OBJBAG" = 1 ]; then
  OB=/perception/object_recognition/detection
  docker exec -u 1000:1000 -d i1_aw bash -c "$S ros2 bag record -o /home/aw/i4_logs/s67/objbag_$TAG /clock $PTT $OB/clustering/objects $OB/objects /perception/object_recognition/tracking/objects /perception/object_recognition/objects /perception/gt/objects /localization/kinematic_state /control/command/control_cmd /vehicle/status/steering_status /vehicle/status/velocity_status > /home/aw/i4_logs/s67/objbag_$TAG.log 2>&1 & echo \$! > /home/aw/i4_logs/s67/objbag_$TAG.pid; wait"
fi
if [ "$TOPLOG" = 1 ]; then
  docker exec -u 1000:1000 -d i1_aw bash -c "top -b -c -d 5 -w 250 > /home/aw/i4_logs/s67/top_$TAG.txt 2>&1 & echo \$! > /home/aw/i4_logs/s67/top_$TAG.pid; wait"
fi
if [ "$STEERBAG" = 1 ]; then
  mkdir -p $I/logs/s75
  docker exec -u 1000:1000 -d i1_aw bash -c "$S ros2 bag record -o /home/aw/i4_logs/s75/steerbag_$TAG /control/command/control_cmd /vehicle/status/steering_status /vehicle/status/velocity_status /localization/kinematic_state > /home/aw/i4_logs/s75/steerbag_$TAG.log 2>&1 & echo \$! > /home/aw/i4_logs/s75/steerbag_$TAG.pid; wait"
fi
if [ "$MODE" = clustering ] && [ "${OBJLOG:-1}" = 1 ]; then
  mkdir -p $I/logs/${OUTD:-s91}
  docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/gt_perception/tools/s90c_obj_log.py --hz ${OBJHZ:-10} --out /home/aw/i4_logs/${OUTD:-s91}/objlog_$TAG.csv > /home/aw/i4_logs/${OUTD:-s91}/objlog_$TAG.log 2>&1 & echo \$! > /home/aw/i4_logs/${OUTD:-s91}/objlog_$TAG.pid; wait"
  sleep 3; echo "$(date +%T) objlog pid $(cat $I/logs/${OUTD:-s91}/objlog_$TAG.pid 2>/dev/null)" >> $LOG
  docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/gt_perception/tools/s93_cw_watch.py --out /home/aw/i4_logs/${OUTD:-s91}/cw_$TAG.csv > /home/aw/i4_logs/${OUTD:-s91}/cw_$TAG.log 2>&1 & echo \$! > /home/aw/i4_logs/${OUTD:-s91}/cw_$TAG.pid; wait"
  sleep 2; echo "$(date +%T) cw_watch pid $(cat $I/logs/${OUTD:-s91}/cw_$TAG.pid 2>/dev/null)" >> $LOG
  # 11/24 A1c: 계획 궤적 기준 옆 벗어남 기록(s97_traj_dev.py)
  docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/gt_perception/tools/s97_traj_dev.py --out /home/aw/i4_logs/${OUTD:-s91}/trajdev_$TAG.csv > /home/aw/i4_logs/${OUTD:-s91}/trajdev_$TAG.log 2>&1 & echo \$! > /home/aw/i4_logs/${OUTD:-s91}/trajdev_$TAG.pid; wait"
  sleep 2; echo "$(date +%T) trajdev pid $(cat $I/logs/${OUTD:-s91}/trajdev_$TAG.pid 2>/dev/null)" >> $LOG
fi
echo "$(date +%T) track $TR scene $SCN cam $CP" >> $LOG
[ -n "$OBJBAG$TOPLOG$STALL" ] && echo "$(date +%T) objbag ${OBJBAG:-0} toplog ${TOPLOG:-0} stall ${STALL:-90}" >> $LOG
if [ -n "$LOOP_SEGS" ]; then
  CUT=$I/logs/i5_run_$TAG.cut; rm -f $CUT; SC1=$I/logs/i5_run_$TAG.segcut
  grep -v '^#' $LOOP_SEGS | while read tag gx gy qz qw wp ix iy iqz iqw exp; do
    [ -s $FAIL ] && { echo "$(date +%T) seg $tag 안 돎: 도구 실패($(grep '^died' $FAIL | cut -c1-120))" >> $LOG; echo "$tag toolfail" >> $CUT; continue; }
    rm -f $SC1
    W=""; [ "$wp" != "-" ] && W=$wp
    TOS=${SEG_TO:-700}; [ -n "$exp" ] && TOS=$(( exp * 2 ))
    echo "$(date +%T) seg $tag start to ${TOS}s (expect ${exp:--})" >> $LOG
    echo "주행 $tag $(date +%T)" > $PHF
    CT=i1_aw TO=$TOS WP=$W bash $T/s90b_ps_goal.sh ${TAG}_$tag $gx $gy $qz $qw > /dev/null & GP=$!
    $PY $T/s90d_seg_watch.py $I/logs/i5_track_$TAG.csv $SC1 --pid $GP --goal $gx,$gy --sec ${OFFSEC:-10} --stop ${STOPSEC:-30} ${ONROAD_POLY:+--onroad-poly $ONROAD_POLY} >> $LOG 2>&1 & OW=$!
    while kill -0 $GP 2>/dev/null; do
      if [ -s $FAIL ]; then kill $GP 2>/dev/null; echo "$(date +%T) seg $tag 끊음: 도구 실패 감지(노드 죽음)" >> $LOG; break; fi
      sleep 1
    done
    wait $GP 2>/dev/null; kill $OW 2>/dev/null
    if [ -s $FAIL ]; then echo "$tag toolfail" >> $CUT; continue; fi
    if [ -s $SC1 ] || ! grep -q "state 3" <(tail -1 $I/logs/ps_goal_${TAG}_$tag.log); then
      why=$(cat $SC1 2>/dev/null); [ -z "$why" ] && why="timeout $(tail -1 $I/logs/ps_goal_${TAG}_$tag.log)"
      echo "$tag $why" >> $CUT; echo "$(date +%T) seg $tag 끊음: $why -> 경로 지우고 다음 구간" >> $LOG
      docker exec -u 1000:1000 i1_aw bash -c "$S timeout 20 ros2 service call /api/operation_mode/change_to_stop autoware_adapi_v1_msgs/srv/ChangeOperationMode {}" 2>&1 | grep -o "success=[A-Za-z]*" | sed "s/^/$(date +%T) change_to_stop /" >> $LOG
      sleep 2
      docker exec -u 1000:1000 i1_aw bash -c "$S timeout 20 ros2 service call /api/routing/clear_route autoware_adapi_v1_msgs/srv/ClearRoute {}" 2>&1 | grep -o "success=[A-Za-z]*" | sed "s/^/$(date +%T) clear_route /" >> $LOG
      sleep 3; continue
    fi
    echo "$(date +%T) seg $tag $(tail -1 $I/logs/ps_goal_${TAG}_$tag.log)" >> $LOG
  done
else
bash $T/i6_stall.sh $TAG $GX $GY ${STALL:-90} & ST=$!
GX=$GX GY=$GY GYAW=$GYAW QZ=$QZ QW=$QW PAIR=$PAIR bash $T/i63_drive.sh $TAG 1500; kill $ST 2>/dev/null
fi
if [ "$SCENE" = scn ] && [ -n "$SCN" ] && kill -0 $SCN 2>/dev/null; then   # 11/28 (1) 꼬리 대기
  echo "꼬리 대기 $(date +%T)" > $PHF; t0=$(date +%s); TL=${SCN_TAIL:-30}
  while kill -0 $SCN 2>/dev/null && [ $(( $(date +%s) - t0 )) -lt $TL ] && [ ! -s $FAIL ]; do sleep 1; done
  if kill -0 $SCN 2>/dev/null; then echo "$(date +%T) scn tail ${TL}s 다 씀, 실행기 아직 돎 -> 끔(남은 시나리오는 잘림)" >> $LOG
  else echo "$(date +%T) scn tail $(( $(date +%s) - t0 ))s 뒤 실행기 스스로 끝남" >> $LOG; fi
fi
[ -n "$AWP" ] && kill $AWP 2>/dev/null; echo "내림 $(date +%T)" > $PHF
[ -s "$FAIL" ] && echo "$(date +%T) 도구 실패 기록 $FAIL" >> $LOG
echo "$(date +%T) drive done" >> $LOG
if [ "$SCENE" = door ] && [ -n "$SCN" ]; then   # 정차 뒤 승하차 단계가 끝날 때까지(최대 180s)
  for i in $(seq 1 90); do kill -0 $SCN 2>/dev/null || break; sleep 2; done; echo "$(date +%T) door scene wait ${i}x2s" >> $LOG
fi
[ -n "$SCN" ] && kill -INT $SCN 2>/dev/null; sleep 2
[ -n "$CP" ] && kill -INT $CP 2>/dev/null
if [ "$BAG" = 1 ]; then BP=$(cat $I/logs/s59/bag_$TAG.pid); docker exec i1_aw kill -INT $BP; sleep 5; echo "$(date +%T) bag pid $BP stopped" >> $LOG; fi
if [ "$OBJBAG" = 1 ]; then OP=$(cat $I/logs/s67/objbag_$TAG.pid); docker exec i1_aw kill -INT $OP; sleep 5; echo "$(date +%T) objbag pid $OP stopped" >> $LOG; fi
[ "$TOPLOG" = 1 ] && docker exec i1_aw kill $(cat $I/logs/s67/top_$TAG.pid)
if [ "$STEERBAG" = 1 ]; then SB=$(cat $I/logs/s75/steerbag_$TAG.pid); docker exec i1_aw kill -INT $SB; sleep 5; echo "$(date +%T) steerbag pid $SB stopped" >> $LOG; fi
if [ -s $I/logs/${OUTD:-s91}/trajdev_$TAG.pid ]; then TDP=$(cat $I/logs/${OUTD:-s91}/trajdev_$TAG.pid); docker exec i1_aw kill -INT $TDP; echo "$(date +%T) trajdev pid $TDP stopped" >> $LOG; fi
if [ -s $I/logs/${OUTD:-s91}/cw_$TAG.pid ]; then CWP=$(cat $I/logs/${OUTD:-s91}/cw_$TAG.pid); docker exec i1_aw kill -INT $CWP; echo "$(date +%T) cw_watch pid $CWP stopped" >> $LOG; fi
if [ -s $I/logs/${OUTD:-s91}/objlog_$TAG.pid ]; then OLP=$(cat $I/logs/${OUTD:-s91}/objlog_$TAG.pid); docker exec i1_aw kill -INT $OLP; sleep 2; echo "$(date +%T) objlog pid $OLP stopped" >> $LOG; fi
kill -INT $TR; sleep 3
# 12/5: 요약 둘(s80·s92)을 브리지·컨테이너 내리기 앞으로 옮김(track 은 바로 위에서 끝남, s80 은 CARLA 지도만 읽음)
if [ -n "$LOOP_SEGS" ]; then   # 11/09 자동 요약(11/13 출력 logs/s85)
  mkdir -p $I/logs/${OUTD:-s91}; SM=$C/integration/config/$SMAP; [ -f "$SM" ] || SM=~/autoware_data/maps/i1_config/$SMAP
  $PY $T/s80_run_summary.py $TAG $LOOP_SEGS $I/logs/${OUTD:-s91}/sum_$TAG.json ${MAP_HOST:+--file map=$MAP_HOST} ${PLATFORMS:+--file platforms=$PLATFORMS} \
    ${ROUTE_FILE:+--file route=$ROUTE_FILE} ${VEH_COMPOSE:+--file veh_compose=$VEH_COMPOSE} ${SMAP:+--file smap=$SM} --file segs=$LOOP_SEGS \
    --file xodr=${XODR_HOST:-$C/map/maps/v321/cbnu_campus_v321.xodr} > $I/logs/${OUTD:-s91}/sum_$TAG.txt 2>&1
  echo "$(date +%T) summary $(head -1 $I/logs/${OUTD:-s91}/sum_$TAG.txt | cut -c1-200)" >> $LOG
fi
if [ -s $I/logs/${OUTD:-s91}/objlog_$TAG.csv ]; then
  OUTD=${OUTD:-s91} $PY $T/s92_stop_summary.py $TAG ${LOOP_SEGS:+--segs $LOOP_SEGS} > $I/logs/${OUTD:-s91}/stops_$TAG.txt 2>&1; echo "$(date +%T) stops $(head -1 $I/logs/${OUTD:-s91}/stops_$TAG.txt | cut -c1-200)" >> $LOG
fi
[ -n "$GATE_DIR" ] && echo "$(date +%T) $(grep -c . $I/logs/i5_run_$TAG.cut 2>/dev/null)" > $GATE_DIR/DONE_${GATE_TAG:-$TAG}   # 12/5: 결과 파일(sum·stops·시나리오 eval) 다 됨 -> 메뉴가 결과 줄을 Autoware 내리기 전에 찍음
echo "$(date +%T) done mark ${GATE_DIR:+$GATE_DIR/DONE_${GATE_TAG:-$TAG}}" >> $LOG
BR=$(cat $BRF 2>/dev/null); BRS=$BR; [ -z "$BR" ] && { BRS=$(docker exec i1_aw pgrep -f "[a]utoware_carla_interface/lib/autoware_carla_interface/autoware_carla_interface"); BR=$(echo "$BRS" | head -1); }; [ -n "$BR" ] && ! docker exec i1_aw kill -0 $BR 2>/dev/null && { echo "$(date +%T) 기록한 bridge pid $BR 이미 없음" >> $LOG; BRS=""; }   # 12/4 (3) 기록한 PID
if [ "$(echo "$BRS" | grep -c .)" = 1 ]; then docker exec i1_aw kill -INT $BR; else echo "$(date +%T) bridge 찾은 PID $(echo $BRS) 가 1개가 아니라 SIGINT 안 보냄, docker stop 으로 내림(s104 규칙)" >> $LOG; fi   # 브리지 정상 종료(자차·센서 스스로 지움)
for i in $(seq 1 ${BR_WAIT:-60}); do docker exec i1_aw kill -0 $BR 2>/dev/null || break; sleep 1; done; echo "$(date +%T) bridge pid $BR sigint wait ${i}s" >> $LOG
[ -n "$BR" ] && docker exec i1_aw kill -0 $BR 2>/dev/null && echo "$(date +%T) 경고 bridge pid $BR ${BR_WAIT:-60}s 안에 안 끝남, docker stop 이 내림" >> $LOG   # 12/4 (4)
docker stop -t 20 i1_aw >> $LOG 2>&1; sleep 2
[ -n "$CP" ] && wait $CP 2>/dev/null
$PY $T/i5_cleanup.py >> $LOG 2>&1
echo "$(date +%T) end" >> $LOG
[ -n "$PWP" ] && kill $PWP 2>/dev/null   # 11/28 전원 감시 끔(PID) + 구간별 전원 표시
if [ -s "$PWC" ]; then
  python3 $T/s100_power_mark.py $LOG --date $RUNDATE --csv $PWC --json $I/logs/${OUTD:-s91}/pw_$TAG.json > $I/logs/${OUTD:-s91}/pw_$TAG.txt 2>&1
  echo "$(date +%T) power $(cut -d'|' -f3 $I/logs/${OUTD:-s91}/pw_$TAG.txt | sort | uniq -c | tr -s ' \n' ' ')" >> $LOG
fi
