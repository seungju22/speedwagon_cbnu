# 판단·제어 쪽에 넘길 자료(인지 시나리오에서 나온 것)

처음 씀 2026-11-18. 11/19 5·6절 더함. 11/20 5절 마무리·7절 바로잡음. 맵·인지 쪽(이 폴더)은 계획 설정을 안 고침. 숫자는 기록에서 뽑은 것만 씀(출처 표시). 팀원 코드는 안 읽음(이번 자료는 Autoware 1.9.0 이미지 설정 파일만 읽음).

## 1. A1 콘 10 km/h: 서지 않고 비켜 지남(결정 4, 11/17)

자리
- 순환 구간 3(후문 안쪽 -> 도서관 남쪽) s140 곧은 길. 콘 지도 좌표 (925.26, 320.72), 노선 가운데 선 오른쪽 0.9 m
- 회차 s93R2_10(10 km/h 구간 3만), 2026-11-17 13:10~13:16

속도
- 셔틀 2.78~2.81 m/s(max_velocity_default 2.78). 비켜 지나는 동안 2.63 m/s까지 줄었다 다시 2.82

시간순(ROS 시각, 객체 기록 integration/logs/s93/objlog_s93R2_10.csv pfactor·vfactor 줄. 시나리오 시각 = ROS + 1,675.8 s)
- 88.4: obstacle_stop STOP, 정지점까지 12.45 m(첫 검출 19.84 m 뒤)
- 88.5~89.7: obstacle_stop STOP 이어짐(12.3 -> 8.9 m). behavior_path_planner(behavior 6) 줄도 같이 남
- 90.4: static_obstacle_avoidance 2(SLOW_DOWN) 6.00 m
- 90.5: static_obstacle_avoidance 4 'left shift' 5.10 m, 5 'right shift' 17.78 m(비키는 길 시작·되돌아옴)
- 90.6~: route-obstacle과 avoidance가 같이 남. 비키는 길이 나온 뒤 obstacle_stop 정지가 풀림(콘이 비키는 길 통로 밖)

비켜 간 궤적(시나리오 틱 integration/logs/s93/scn_s93R2_10/s93R2_10_A1_10.csv, 셔틀 차체 가운데 기준 콘 자리)
- 콘 앞 17 m: 콘이 셔틀 가운데 오른쪽 0.72 m
- 콘 앞 11.6 m: 1.49 m
- 콘 앞 6.0 m: 1.84 m
- 콘 옆(앞뒤 겹침): 1.60~1.64 m
- 지난 뒤: 1.70 m 근처로 돌아감
- 셔틀 차체 옆면(반폭 0.994 m)에서 콘 가운데까지 최소 0.61 m(1772.67 s, 2.80 m/s)

최소 간격
- 평가기 값 0.0 m는 CARLA 콘 bbox 폭 1.236 m(static.prop.trafficcone01 bounding_box)로 잰 것. 실제 콘보다 큼
- 콘 LiDAR 클러스터 크기(같은 회차 74줄) 최대 0.43 x 0.51 m -> 반폭 약 0.25 m
- 실제 옆 간격 = 0.61 - 0.25 = 약 0.36 m(어림). obstacle_stop·static_obstacle_avoidance 옆 여유 설정과 견줄 것

어느 모듈이 정했나
- 비켜 가기: static_obstacle_avoidance(behavior_path_planner). 객체가 UNKNOWN·속도 0이라 '선 물체'로 봄
- 15 km/h 같은 자리(s93R1_15)는 obstacle_stop으로 콘 5.38 m 앞에 섬. 10 km/h는 정지 거리가 짧아 비키는 길을 낼 시간이 됨(가설, 확인 안 함)

넘기는 질문
- 셔틀이 차로 위 작은 물체를 비켜 가도 되는지, 서야 하는지(운영 규칙)
- 비켜 간다면 옆 여유(지금 약 0.36 m)를 얼마로 할지

## 2. 교차로·가로지르는 물체(D6, B7, C1 공통, 11/18 1단계)

자리·결과(11/17)
- D6: 구간 3 s337 T 교차로(road 1608), 오른쪽 옆길에서 나와 좌회전하는 차(4 m/s). 37.3 m에서 잡았으나 1.18 m/s로 닿음
- B7: 구간 2 s880, 인도에서 차로를 가로지르는 어린이(1.2 m/s). 1.21 m/s로 닿음
- C1: 구간 2 s560~670 굽은 길 자전거. 실행기 결함(직선 다리)이 주 까닭. 0.84 m/s로 닿음

계획 쪽 설정(Autoware 1.9.0 이미지 autoware_launch config, 읽기만)
- obstacle_stop: check_outside unknown false, ignore_crossing_obstacle true, unknown limit_min_acc -1.2, detection_height top_limit unknown 1.0 m
- run_out: target_labels PEDESTRIAN·BICYCLE·MOTORCYCLE(UNKNOWN 아님)
- dynamic_obstacle_stop: minimum_object_velocity 0.5 m/s, time_horizon 5 s, ignore_unavoidable_collisions true. (11/18에 '라벨 거름 없음'이라 적었으나 틀림. 차 라벨만 봄, 4절)
- 클러스터링만 쓰면 객체가 모두 UNKNOWN이라 위 셋 중 미리 서는 모듈이 없음(dynamic_obstacle_stop도 UNKNOWN을 거름, 4절. 11/18 고침)

인지 쪽에서 한 것
- 추적 설정 사본으로 UNKNOWN 속도를 켬(perception/config/s93b_multi_object_tracker_node_unkmotion.param.yaml). 결과는 아래 3절(11/18 3단계)

넘기는 질문
- 가로지르는 UNKNOWN 물체를 어느 모듈로 세울지(dynamic_obstacle_stop으로 될지, obstacle_stop check_outside를 켤지)
- ignore_unavoidable_collisions true면 '못 피하는 충돌'은 버림. 셔틀 운영에서 이 값을 둘지

## 3. 11/18 3단계 결과(고친 인지 사본으로 다시 돌린 것)
- 추적 속도 켬(unknown motion output true) 두 번, 안 고침 두 번. D6 네 번 모두 상자 겹침 0.0 m, obstacle_stop이 간격 3.6~3.8 m에서 섬(셔틀 2.87~3.37 m/s). 결정(11/18): '움직이는 중 충돌'로 셈
- 추적 속도를 켜도 dynamic_obstacle_stop 줄은 한 번도 안 나옴(아래 4절이 까닭)
- 근거 integration/docs/s93b_report.md 3a, integration/logs/s93b/a/re_R5.jsonl

## 4. dynamic_obstacle_stop이 D6에 반응 안 한 까닭(11/18 1b, 읽기만)

켜져 있는지
- 켜짐. autoware_launch config/planning/preset/default_preset.yaml launch_dynamic_obstacle_stop_module default "true"(1.9.0 이미지). 우리 실행 오버레이·런치 인자에 이 값 바꾸는 줄 없음(integration/config, integration/docs/tools grep 0)
- 객체 기록은 /planning/planning_factors/dynamic_obstacle_stop을 구독함(perception/tools/s90c_obj_log.py PF 목록). 93·93b 회차 10번 모두 이 모듈 줄 0

주요 인자(1.9.0 이미지 autoware_launch .../motion_velocity_planner/dynamic_obstacle_stop.param.yaml, 모듈 기본 파일과 같음)
- extra_object_width 1.0 m
- minimum_object_velocity 0.5 m/s
- stop_distance_buffer 0.5 m
- time_horizon 5.0 s
- hysteresis 1.0 m
- add_stop_duration_buffer 0.5 s(충돌이 이 시간 이어져야 정지점 넣음)
- remove_stop_duration_buffer 1.0 s
- minimum_object_distance_from_ego_trajectory 1.0 m
- ignore_unavoidable_collisions true

거름 조건(공식 문서와 소스, 판 차이 있음)
- 문서 https://autowarefoundation.github.io/autoware_universe/main/planning/motion_velocity_planner/autoware_motion_velocity_dynamic_obstacle_stop_module/ : 'it is a vehicle (pedestrians are ignored)', 속도 > minimum_object_velocity, 자차와 너무 가깝지 않음, 피할 수 없지 않음, 자차 궤적 가까이
- 소스(main) src/object_filtering.cpp is_vehicle: 라벨 CAR·BUS·TRUCK·TRAILER·MOTORCYCLE·BICYCLE 중 하나. UNKNOWN은 없음
- 판 차이: 위 둘은 main. 1.9.0 이미지 라이브러리(libautoware_motion_velocity_dynamic_obstacle_stop_module)에 dynamic_obstacle_stop::is_vehicle·is_unavoidable 심볼이 있어 같은 거름이 있다고 봄. 라벨 목록이 1.9.0과 같은지는 소스로 확인 못 함
- 직선 길: 물체가 지금 방향·속도로 간다고 보고 time_horizon 동안 사각형(폭 = 물체 폭 + extra_object_width). 예측 경로는 안 씀
- 정지 판단 타이머는 물체별(ObjectStopDecisionMap = unordered_map<std::string, ...>, 키는 UUID로 봄)

D6에서 걸린 곳(11/18 R3 추적 속도 켬 bag 창, integration/logs/s93c/a/d6_dos.py -> d6_dos_R3.txt)
- 차 2.5 m 안 추적 객체 214/216 틱. 라벨 모두 0(UNKNOWN)이라 첫 조건 is_vehicle에서 빠짐. 다른 조건은 보기 전에 끝남
- 그 밖의 조건(참고)
  - 속도 0.5 m/s 넘은 틱 43(sim 483.9부터 약 4.3 s, 간격 21 m 근처부터). 넘음
  - 추적 객체 방향(yaw)은 자차 yaw와 같음(차이 0도). 다각형(UNKNOWN) 추적 객체는 방향 없이 자차 방향을 그대로 받음 -> 모듈의 직선 길은 차 실제 진행(약 -129도)이 아니라 자차와 같은 방향으로 그려짐. 라벨을 고쳐도 직선 길이 셔틀 길을 가로지르지 않을 수 있음(확인 못 함)
  - 반대 방향(135도 넘음) 아님. 그래서 피할 수 없음 판정에는 안 걸림
  - 추적 ID 4개, 지속 0.8·1.1·2.4·17.3 s. 모두 0.5 s 넘음 -> ID 끊김이 타이머를 막은 것은 아님(R3 기준)
- 정리: D6에서 dynamic_obstacle_stop이 안 선 첫 까닭은 라벨(UNKNOWN). 11/18에 적은 '속도 0 이라서'는 부 까닭(속도를 켜도 라벨에서 걸림)

넘기는 질문(4절 추가)
- 클러스터링 객체에 라벨이 없을 때 가로지르는 물체를 어느 모듈이 맡을지(obstacle_stop check_outside unknown, run_out target_labels에 UNKNOWN, 또는 인지 쪽 분류기)
- 계획 설정은 이 폴더에서 안 바꿈. 인지 쪽에서 할 수 있는 것은 분류(차 라벨)와 방향 추정. 지금 인지 범위(클러스터링)에 분류기는 없음


## 5. D6를 인지 쪽(크기 라벨)으로 고쳐 보기: 안 됨(11/19 2b)
- 결정 6(11/19): 계획 설정은 안 건드리고 인지 쪽에서 먼저 시험
- 한 것: 클러스터에 크기(길이·폭·높이·바닥 높이)로 CAR 라벨을 붙이는 노드(perception/tools/s91_size_label.py)를 클러스터와 모양 추정 사이에 끼움 + 추적 속도 켬(s93b 사본). 기록 대 보기에서 10 m 안 차 99%·사람 0.15%·자전거 0%가 차로 붙음(integration/logs/s91/b/rule_final.json)
- 결과(회차 s91B1_lbl, D6 두 번): 둘 다 못 넘음
  - 1번째: 약 25 m에서 CAR로 붙었으나 obstacle_stop이 닿은 뒤에야 나옴(정지점 -4.8 m). 4.18 m/s 상자 겹침
  - 2번째: 간격 1.6 m에서 브레이크, 0.39 m/s 닿음
  - dynamic_obstacle_stop 줄 0. 이전 판(UNKNOWN, 속도 0)은 obstacle_stop이 3.6~3.8 m에서 세웠음 -> 라벨을 붙이니 나빠짐
- 읽기(설정 근거, 소스 확인 전): 1.9.0 obstacle_stop ignore_crossing_obstacle true, crossing_obstacle traj_angle_threshold 70도·collision_time_margin 1.0 s. 차 라벨에 속도·방향이 붙으면 '가로지르는 물체'로 빠지고, 그 몫을 맡을 dynamic_obstacle_stop도 반응 안 함
- 넘기는 질문(4절에 더함)
  - 가로지르는 차를 dynamic_obstacle_stop으로 맡게 하려면 무엇이 더 필요한지(방향·피할 수 없음 판정·add_stop_duration_buffer)
  - obstacle_stop ignore_crossing_obstacle를 셔틀 운영에서 끌지
  - 인지 쪽 라벨만으로는 안 됨. 라벨을 붙이면 obstacle_stop이 오히려 늦어지는 것을 같이 넘김
- 마무리(결정 11/20): 크기 라벨 + 추적 속도는 버림. 추적 속도 켬도 기본으로 안 함. 인지 쪽 시험은 더 하지 않음. D6은 인지 한계 표(docs/perception_scenarios.md)에 올리고, 계획 쪽 대안은 아래로 넘김
  - (가) obstacle_stop: 클러스터 객체(UNKNOWN·속도 0)를 '길 안 정지 물체'로 세우는 지금 동작이 D6에서 3.6~3.8 m 앞 정지를 냄(93b 네 번). 셔틀 속도(10~15 km/h)와 교차로 진입 감속으로 이 간격을 늘릴지
  - (나) dynamic_obstacle_stop: 대상 라벨에 UNKNOWN이 없음(4절). 라벨을 넣거나 run_out(target_labels UNKNOWN) 같은 다른 모듈로 맡길지
  - (다) 교차로 진입 전 속도 제한(지도 쪽 speed_limit로도 할 수 있음, 규민 판단)

## 6. 목표 바로 앞 오래 섬: static_obstacle_avoidance 돌아오기 끝 자리(11/19 1c)
- 자리: 93c 회차 s93cB1_nofix 구간 2 끝(후문 안 목표 3.9 m 앞, 지도 (887.5, 343.5)). 576 s 서서 시간 끝
- 기록: 그동안 명령 가속 -1.5(vehicle_cmd_gate 정지 유지)·브레이크 0.124, velocity_factors 0줄
- 실행 로그: behavior_path_planner static_obstacle_avoidance 'ego overran return shift dead line. do nothing.' 1번(서기 직전), 'module doesn't have return shift line.' 194번(서 있는 내내). MRM·다시 짜기 줄 0
- 설치 값(1.9.0 static_obstacle_avoidance.param.yaml): return_dead_line goal enable true·buffer 3.0 m, unknown 회피 대상 true
- 앞 물체: 앞 5.6 m·오른쪽 2.1 m에 UNKNOWN 클러스터(점 5). 다른 네 회차는 같은 목표 0.4 m 안에 섬
- 원인 후보: 목표 바로 앞 UNKNOWN을 비키려 옆으로 옮겼다가, 목표 3 m 앞까지 돌아올 거리가 모자라 모듈이 '아무것도 안 함'으로 멈춤. mission_planner 도착 판정(1.0 m) 밖이라 끝나지 않음. velocity_factors를 내지 않는 정지
- 넘기는 질문: 목표 가까이 정지 물체가 있을 때 회피를 할지(return_dead_line buffer, 목표 근처 회피 끔), 도착 판정 거리를 셔틀 운영에 맞게 둘지
- 2c 무작위 목적지에서 같은 꼴을 셈(11/19 보고서 2c)

## 7. 급한 꺾임에서 까닭 줄 없이 섬: path_optimizer면 밖 정지(11/19 2c)
- 자리: 무작위 목적지 R04 (497.3, 889.4), R08 (528.9, 334.3), R11 (513.8, 342.3). 셋 다 교차로·입구 급한 꺾임, 0.6~1.5 m/s에서 섬. 300 s 넘게 못 떠남
- 기록: velocity_factors·planning_factors 줄 0, 운행 모드 자율(2), MRM 정상(state 1), 경로 SET. 명령 속도 0·가속 -1.5(정지 유지)
- 살아 있는 계획 탐침(R08·R11, integration/logs/s91/c/trjprobe.py): behavior path 속도 5.56 그대로, path_optimizer 궤적 8~10번째 점부터 속도 0
- 설치 값(1.9.0 path_optimizer.param.yaml): enable_outside_drivable_area_stop true, use_footprint_polygon_for_outside_drivable_area_check false(모서리 점만), vehicle_stop_margin_outside_drivable_area 0.0
- 정지 때 차체 모서리 하나가 경로 레인렛 밖 R04 0.36 m·R08 0.88 m
- 조향: 명령 -0.697 대 실제 -0.643 rad(R04). 차 0.054 < converged_steer_rad 0.1이라 '조향 수렴까지 정지 유지'는 아님. 우리 vehicle_info max_steer_angle 0.77 rad, CARLA 스프린터 실제는 0.643 근처에서 머묾
- 읽기: 계획이 0.77 rad까지 쓰는 꺾임을 내고 차는 0.643 rad밖에 못 꺾어 바깥으로 밀림 -> 차체 모서리가 면 밖 -> path_optimizer가 자기 자리에 정지점을 넣어 다시 못 떠남. 원인 후보(소스 확인 전)
- 넘기는 질문: vehicle_info max_steer_angle을 CARLA 실제 값에 맞출지(인지·맵 쪽에서는 안 바꿈, 규민 판단), 면 밖 정지 뒤 다시 출발할 길(되돌아오기)이 필요한지
- 바로잡음(11/20 2a): '실제 0.643 rad'은 브리지가 보고하는 왼앞바퀴 각(오른쪽으로 꺾을 땐 바깥 바퀴). 1.9.0 autoware_carla_interface carla_ros.py는 steering_tire_angle에 FL 바퀴 각만 넣음. 11/3·11/4 실측으로 명령 0.7 -> FL 37.0도·FR 49.0도, 등가각 0.72~0.73. CARLA는 steer 1.0에서 등가 약 1.0 rad까지 꺾음. 그러니 차가 0.643에서 막히는 것은 아님
- 11/20 지도 고침: R02·R04·R08·R11 자리 가운데 선 필요 조향(4m 창) 0.82·0.78·1.21·1.21 -> 0.59·0.51·0.86·0.69 rad. 고친 뒤 시험(A 0.643 / B CARLA 앞바퀴 0.77 rad): 두 판 모두 R04만 도착, R11은 같은 자리(새 들목 연결 앞)에서 섬. 선 동안 vehicle_cmd_gate 'Steering angle change rate limit: constraint(delta)=±0.000'이 이어짐(서 있으면 조향을 못 바꿈)
- 넘기는 질문 더함: 정지 상태 조향 변화 한계(속도 0에서 0)가 급한 꺾임 정지 뒤 다시 못 떠나는 것과 관계 있는지, 보고 바퀴 각이 등가각이 아닌 것을 제어가 어떻게 받는지

## 8. 쌍 22: 1334로 드는 75434에서 섬(11/24 두 번, 11/25 넘김)
- 회차 s97P4·P8(지도 v3.26·Lanelet2 v3.3zb), 자리 (345.7, 852.7~852.9), 목표 352.6m 앞. 까닭 줄 0
- 서 있는 동안 읽은 것(integration/logs/s97/probe_s97P8_pr_0.txt): 행동 계획 경로 163점 모두 5.56 m/s, path_optimizer 궤적만 8번째 점에서 0. 7절과 같은 '주행 가능 면 밖 정지' 꼴(1.9.0 enable_outside_drivable_area_stop)
- 지도 쪽 어림(11/25, 잰 값 아님): 이 길이 지나는 새 우회전 연결(86394, v3.3zc에서 86364, 원호 R 4.5m)은 가운데 선을 그대로 따라도 차체 안쪽 여유 약 0.08m·바깥 앞 모서리 여유 약 0.15m. 쌍 11·21·26은 목표가 바로 뒤라 느리게 들고, 22만 그대로 지나가는 경로
- 11/25에서 궤적 점·면 경계를 다 남기는 기록기(integration/logs/s98/c/trjdump.py)를 만들었으나 CARLA 단계가 메모리 중단으로 멈춰 못 씀
- 계획 쪽 대안(후보): path_optimizer의 면 밖 정지 판정 여유, 급한 연결에서 경로 최적화 대신 행동 계획 경로를 그대로 쓰는 설정. 지도 쪽은 연결 안쪽을 더 못 넓힘(1334 오른쪽 인도 끝, s96c 고침 목록 N_IN 0.6)
- 상태: 알려진 한계(30쌍 중 22 못 감)
- 11/25 기록(결정 7, 고치지 않음): 회차 s98bP6_pr(v3.3zc) 같은 자리 (345.75, 852.90)에서 섬. 기록 integration/logs/s98b/c/trj_s98bP6_pr_0.json(trjdump.py), 검사 integration/logs/s98b/a/p22_traj_check.txt·p22_bound_end.txt
  - 행동 계획 경로 163점 모두 5.56 m/s. path_optimizer 궤적 607점, 8번째 점(345.72, 852.85 = 자차 자리)부터 0
  - 행동 계획 경로의 주행 가능 면 경계가 왼쪽·오른쪽 7점뿐이고 레인렛 75434 중간에서 끝남: 왼쪽 끝 (343.04, 851.03)(75434 왼쪽 선 26/106번째 점 근처), 오른쪽 끝 (346.09, 849.63)(오른쪽 선 79/105번째 점 근처). 자차는 그 끝보다 약 2m 앞
  - 경계 점(왼쪽) (340.99, 846.57) (341.30, 847.24) (341.72, 848.15) (342.13, 849.05) (342.55, 849.96) (342.97, 850.87) (343.04, 851.03)
  - 경계 점(오른쪽) (344.03, 845.17) (344.32, 845.78) (344.74, 846.69) (345.15, 847.60) (345.57, 848.51) (345.99, 849.42) (346.09, 849.63)
  - 자차 가운데 점이 v3.3zc의 어느 레인렛 다각형 안에도 안 듦(지도 좌표 local_x·local_y로 셈)
  - 읽기: 7절 '원호 R 4.5 여유' 어림과 다른 꼴. 경로는 이어지는데 면이 자차 뒤에서 끊겨 path_optimizer가 면 밖 정지. 면이 왜 75434 중간에서 끊기는지(자차가 레인렛 밖으로 판정돼 현재 레인렛 고르기가 어긋나는지 등)는 못 가림
  - 비슷한 사례(공식): autowarefoundation discussion #2989(꺾을 때 면 밖 궤적으로 섬, drivable_area_expansion 제안), Drivable Area design 문서(경계가 경로 앞·끝을 덮어야 함). main 기준이라 1.9.0과 판 차이 있을 수 있음

- 11/26(결정 2): 지도 쪽은 더 고치지 않음. 쌍 11·21·22는 알려진 한계로 두고 계획 쪽 대안으로 넘김
  - 쌍 11·21: 목표(정문 안쪽 남동 승강장) 4.5~6 m 앞에서 섬. 97(v3.3zb)·98b(v3.3zc) 같은 자리(98b 2b 그림 integration/docs/s98b_page/p11_stops.png). 98의 지도 원인 후보(목표가 뒤 토막 시작 2.5 m 안)는 틀림. 차 앞 끝이 목표 자리에 닿을 때 서는 꼴로 봄(잰 값으로 본 짐작). 볼 것: 목표 앞 정지 거리와 도착 판정, 행동 계획 경로가 목표 앞에서 끝나는 까닭
  - 쌍 22: 주행 가능 면 경계가 자차 2 m 뒤(레인렛 75434 중간)에서 끊겨 path_optimizer가 면 밖 정지. 볼 것: drivable_area_expansion으로 면 늘리기, 면 밖 정지 판정 여유, 경계가 경로 앞·끝을 덮는지
  - 출처(공식, main 기준이라 1.9.0과 판 차이 있을 수 있음)
    - Drivable Area design: https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_planner_common/docs/behavior_path_planner_drivable_area_design/ (왼쪽·오른쪽 경계가 경로 앞과 끝을 덮어야 한다는 전제)
    - Path optimizer: https://autowarefoundation.github.io/autoware_universe/main/planning/autoware_path_optimizer (궤적이 면 밖으로 처음 나가는 점에 속도 0)
    - discussion #2989 Vehicle sometimes gets stuck when turning: https://github.com/orgs/autowarefoundation/discussions/2989 (궤적 차체가 면 밖으로 나가 섬, drivable_area_expansion.param.yaml 인자로 늘리라는 답)
  - 30쌍 나눔(map_done_criteria.md ②): 안정 도착 27(97 표) / 들쭉날쭉 21(97·98b 다섯 번 중 두 번 도착) / 못 감 11·22

## 9. B8 가로수 옆 보행자가 차로로: 인지는 잡았는데 늦게 섬(11/24 C5, 11/25 기록 분석)
- 회차 s97C5_b8(15 km/h). 시간 줄(CARLA 시각, 제어 기록은 0.45 s 늦게 찍혀 맞춤)
  - 첫 검출 간격 9.79m(충돌 2.7 s 전), 2277.2부터 추적 객체(UNKNOWN)로 끊김 없음
  - 첫 정지 명령 2279.01, 간격 2.16m, 보행자가 차체 폭 안으로 0.23m 든 때. 그 전까지 15 km/h로 가속
  - 충돌 2279.71, 자차 2.84 m/s
- 판정: 인지 늦음 아님. 계획이 차체 폭 안에 든 뒤에만 섬. UNKNOWN이라 dynamic_obstacle_stop 대상이 아니고(4절), 걸어 들어올 것을 예측해 미리 줄이지 않음. 2절 B7·D6와 같은 꼴
- 인지 쪽 고침은 이미 해 봤으나 안 됨(5절, perception_scenarios.md B7·D6). 계획 쪽에서 볼 것: 차로 옆 움직이는 UNKNOWN에 미리 속도 줄이기
- 근거 integration/docs/s98_report.md 1d
- 11/25 덧붙임: 지금 기본 인지는 추적 속도를 꺼 둬서 UNKNOWN 객체 속도가 0으로 나감(enable_motion_output.unknown false, s93c 2b). 11/19에 버린 판은 '크기 라벨 + 추적 속도'를 같이 켠 것(s91 2b)이고, '추적 속도만' 켠 판의 B8 결과는 11/25 전까지 없음. 11/25 시험 결과는 아래 11절

## 10. 컨테이너 죽음(11/25 표)
- 런치 로그 296개 전수에서 8번. 주행 중 셋은 모두 behavior_planning_container, '새 경로 받는 때', 문구 'RCLError: failed to add guard condition to wait set: guard condition implementation is invalid'(exit -6)
  - s82loop_cl(11/11) 구간 1, s93R5_15(11/17) 구간 4, s97C3_fbd(11/24) 구간 5
- 기동 중 셋은 pointcloud_container(-11·-6·-11), 그 부팅 첫·둘째 기동. 단계 모름 둘(r30·r30b 10/11, behavior_planning, -6)
- 감시: integration/docs/tools/s98_alive_watch.sh가 죽음 때 단계(기동 중 / 주행 <구간>)·컨테이너 이름을 적고 integration/logs/container_deaths_s98.csv에 한 줄. 주행 중 죽음이면 그 회차 남은 구간은 도구 실패
- 표 integration/logs/s98/a/container_deaths_all.txt. 외부 사례(problem_log 15번): ros2/rmw_fastrtps #777, ros2/rclcpp #2445·#1404(모두 Humble 일반, 1.9.0 같은 까닭인지 확인 못 함)

- 11/26 덧붙임: 동결 판 순환 3바퀴 회차 s99L3_cl 2바퀴 구간 5 경로를 받는 순간 같은 죽음(behavior_planning_container exit -6, 같은 RCLError 문구, 2026-11-26 14:44:31). 런치 로그 기준 9번째, 주행 중 넷째. 넷 모두 '새 경로 받는 때'(integration/logs/s99/phase_s99L3_cl.txt)

- 11/27 덧붙임: s99bL3_cl 1바퀴 6/6 뒤 2바퀴 구간 1 경로를 받는 순간 같은 죽음(exit -6, 같은 문구, 2026-11-27 14:49). 10번째, 주행 중 다섯째. 표 integration/logs/s99b/container_deaths_s99b.txt

- 11/27 판정(결정 2): 메모리 탓 아님으로 보고 계획 쪽 몫으로 넘김
  - 근거 1: 99·99b 죽은 시각 앞뒤 journalctl 커널 OOM 줄 0, systemd-oomd kill 0(11월 전체도 0)
  - 근거 2: 종료가 'terminate called after throwing an instance of rclcpp::exceptions::RCLError' 뒤 SIGABRT(exit -6). 커널 OOM 킬러는 SIGKILL(-9)
  - 근거 3: 99b 죽음 때 가용 2,042MiB·swap 988MiB(integration/logs/s99b/toolfail_s99bL3_cl.txt)
  - 근거 4: 99c 순환 3바퀴(새 경로 18번)에서 behavior_planning_container RSS 2·3바퀴 379 -> 394MiB로 평평, 죽음 0(integration/logs/s99c/death/mem_by_lap.txt, memrec.csv 5 s 기록)
  - 로그: 죽음 때 직전 로그 8줄 integration/logs/s99b/toolfail_s99bL3_cl.txt, integration/logs/s99/toolfail_s99L3_cl.txt. 런치 로그 integration/logs/i5_launch_s99bL3_cl.log
  - 계획 쪽에 볼 것: 'New uuid route is received. Resetting modules.' 바로 뒤 start_planner·goal_planner 콜백 끝 줄 다음에 guard condition이 무효가 됨. 모듈 초기화 때 사라지는 타이머·구독의 guard condition을 대기 집합에 다시 넣는 경합으로 보임(추정, 확인 안 함). 외부 사례 ros2/rclcpp #2445·#1404, ros2/rmw_fastrtps #777(Humble 일반)
  - 시연 중 죽으면 CARLA는 두고 Autoware만 다시 띄움(198 s, docs/handoff/README.md)

## 11. 추적 속도만 켠 시험 결과(11/25 시험, 보고서 3절)
- 판: 추적 설정 enable_motion_output.unknown true 한 줄(perception/config/s98b_multi_object_tracker_node_trkonly.param.yaml, 오버레이 integration/config/s98b_sprinter_brmap_trkonly.override.yaml). 크기 라벨 없음, 최소 점 5
- B8 두 번(15 km/h, 칸: 회차 / 첫 최종 객체 간격 / 보행자 추적 속도(정답 1.2 m/s) / 추적 ID 수 / 첫 정지 명령 간격·자차 속도 / 결과)
  - s98bT_b81 / 6.55m(트리거 간격 8.27m로 늦게 걸림) / 0 -> 최대 0.32 / 5 / 0.59m·4.14 m/s / 움직이는 중 충돌 4.20 m/s
  - s98bT_b82 / 10.31m / 0 / 7 / 12.95m·3.35 m/s(트리거 순간, 보행자 검출 전, 까닭 줄 behavior_path_planner만) / 충돌 0, 최소 2.18m
  - 끈 판(97 C5, 같은 도구로 다시 셈) / 9.79m / 0 / 6 / 4.32m·3.91 m/s / 움직이는 중 충돌 2.84 m/s
- 거짓 정지(순환 구간 1): 0. 움직인다고 잘못 본 거짓 647줄·118 ID(차로 위 0)
- 설치 판 설정에서 UNKNOWN 속도를 쓰는 곳: obstacle_stop 안쪽(check_inside)·obstacle_cruise 안쪽뿐. run_out(PEDESTRIAN·BICYCLE·MOTORCYCLE)·dynamic_obstacle_stop(차 라벨)·obstacle_slow_down(unknown false)·obstacle_stop 끼어들기 예측(check_outside unknown false)은 UNKNOWN을 안 씀
- 판정: 기본 안 함(끈 채로). 인지 쪽 설정만으로는 B8을 못 고침. 계획 쪽에서 볼 것은 9절과 같음(차로 옆 움직이는 UNKNOWN에 미리 속도 줄이기). 보행자 속도 추정이 느린 것(1.7 s에 0.32 m/s)은 추적기 소스 몫
- 근거: integration/docs/s98b_report.md 3, integration/logs/s98b/a/b8eval_T1·T2·s97C5.json
- 11/26(결정 3): 추적 속도는 끈 채로 기본. 보행자 위치 검출은 되나 속도 추정은 0~0.32 m/s(정답 1.2 m/s). 클러스터 객체 추적의 속도 추정 한계라 끄고 보행자 구간 10 km/h로 보완. 원인 후보·고칠 거리는 docs/perception_scenarios.md 알려진 한계 표
- 11/30(11/30): 설정 사본만으로 보행자 속도 고치기 시험. 기본 후보 없음, 기본은 끈 채로
  - 후보 C1: 클러스터에 사람 크기 라벨(perception/tools/s102_ped_label.py, s102_fac_swap_ped.sh). C3: C1 + 추적기 고름 표(polygon·pedestrian -> pedestrian_and_bicycle_tracker, perception/config/s102_data_association_matrix_ped.param.yaml)
  - B8 두 번씩 + 같은 부팅 끔 한 번, 다섯 회차 모두 움직이는 중 충돌(2.17~4.16 m/s). 첫 정지 명령 간격 끔 1.87 m -> C1·C3 0.63~4.99 m
  - 보행자 모델로 이어진 C3 b81은 추적 속도 가운데 1.08 m/s(정답 1.2), 예측 겹침 간격 4.87 m. 그래도 자차 4.09 m/s에서 정지 명령이 간격 4.26 m라 못 섬
  - 사람 라벨이 붙으면 run_out·road_user_stop이 정지 까닭에 나옴(끔 판은 behavior_path_planner·obstacle_stop만)
  - 한계: UNKNOWN 다각형 추적 속도가 0으로 깎이는 것은 소스 상수 몫. autoware_universe 커밋 82bf9b20 perception/autoware_multi_object_tracker/lib/tracker/trackers/polygon_tracker.cpp
    - q_stddev_vx·q_stddev_vy = 9.8 * 0.5 (46~47줄 근처, 속도 잡음)
    - p0_stddev_vx·p0_stddev_vy = kmph2mps(10) (92~93줄 근처, 첫 속도 표준편차)
    - getTrackedObject의 enable_motion_output_ 거름(241~247줄 근처, 끄면 속도 0)
    - suppressUncertainVelocity의 vel_cov_buffer = 0.3, vel_limit = dir_stddev - vel_cov_buffer(254~286줄 근처, 불확실 속도 깎기)
    - 줄 번호는 공식 GitHub raw 파일을 읽고 센 값(확인 안 함). 이미지 .so가 같은 커밋으로 빌드됐는지는 못 봄
  - 고치려면 빌드 필요. 팀원 이미지가 같아야 해서 지금은 안 함, 발표 뒤 후보(결정 1, 11/30)
  - 계획 쪽에 넘길 것: 속도가 맞게 나와도 B8은 정지 거리 부족. 차로 옆 걷는 물체에 미리 감속(9절)이 먼저
  - 근거: integration/docs/s103_report.md 1d·2, integration/logs/s103/a/b8eval_s103*.json, integration/logs/s103/b/results.txt
