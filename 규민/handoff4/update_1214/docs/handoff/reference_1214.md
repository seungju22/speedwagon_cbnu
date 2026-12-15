# 팀원용 기준표(12/14)

CARLA 없이 읽는 숫자 모음. 숫자마다 출처 파일과 줄을 붙임.
좌표 변환: 지도 좌표 (x, y, yaw) = CARLA (x, -y, -yaw). yaw는 동쪽 0, 반시계 +(지도 기준).
줄 번호는 12/14 파일 기준. 파일은 동결 11/27 묶음이라 바이트가 바뀌지 않음(map/maps/frozen_1127.sha256).
경로는 저장소 규민/handoff4/ 아래 기준(설치하면 ~/campus_mobility_sim/ 아래 같은 자리). 다른 묶음에 있는 것은 규민/ 부터 적음.

## 쓸 지도
- 도로망 xodr v3.26: map/maps/v326/cbnu_campus_v326.xodr, sha256 edb3b42b…(docs/handoff/frozen_list.tsv 2줄)
- Lanelet2 v3.3zb: map/maps/v33zb/lanelet2_map.osm, sha256 4f35823f…(frozen_list.tsv 3줄)
- Autoware 마운트 사본: integration/maps/s96c_v33zb/OpenDriveMap/(frozen_list.tsv 5·6줄, 같은 해시)
- v3.3d가 아님. 예전 공유본 v3.3d를 쓰고 있으면 v3.3zb로 바꿀 것

## 노선 정류장 6곳(차가 서는 자리 = 뒷축 가운데 base_link 목표)
차례와 이름: map/data/routes/circulation_v33k_r1_sprinter.yaml 15·29·43·57·71·85줄(각 via 블록 18·32·46·60·74·88줄, goal 블록 22·36·50·64·78·92줄)
자리: 정류장 v4 map/data/shuttle_platforms_v33k_r1_sprinter.yaml의 base_link_goal(아래 '줄'). 두 파일 값이 같음

1 정문 안쪽(main_gate_inner_nw), 1062줄
- 지도 x 381.359, y 888.625, yaw 144.18
- CARLA x 381.359, y -888.625, yaw -144.18
- via(서기 전 지나는 점, 요청 없으면 이 점만 지남) 지도 x 380.126, y 889.515, yaw 144.18: 노선 파일 18줄
2 양성재(yangseong_se), 625줄
- 지도 x 213.943, y 550.964, yaw -65.85
- CARLA x 213.943, y -550.964, yaw 65.85
- via(서기 전 지나는 점, 요청 없으면 이 점만 지남) 지도 x 214.567, y 549.574, yaw -65.74: 노선 파일 32줄
3 후문 안쪽(back_gate_inner_se), 1135줄
- 지도 x 890.607, y 341.257, yaw -35.61
- CARLA x 890.607, y -341.257, yaw 35.61
- via(서기 전 지나는 점, 요청 없으면 이 점만 지남) 지도 x 891.843, y 340.372, yaw -35.61: 노선 파일 46줄
- 후문 안쪽 정류장은 11/14에 고리 입구 앞으로 옮김(약 85 m). 그 전 좌표 959.052, 289.852는 지금 지도와 안 맞음
4 도서관 남문 건너편(lib_south_nw), 364줄
- 지도 x 572.856, y 566.148, yaw 152.91
- CARLA x 572.856, y -566.148, yaw -152.91
- via(서기 전 지나는 점, 요청 없으면 이 점만 지남) 지도 x 571.503, y 566.84, yaw 152.91: 노선 파일 60줄
5 도서관 북문(lib_north), 214줄
- 지도 x 654.066, y 681.836, yaw -35.52
- CARLA x 654.066, y -681.836, yaw 35.52
- via(서기 전 지나는 점, 요청 없으면 이 점만 지남) 지도 x 655.303, y 680.953, yaw -35.52: 노선 파일 74줄
6 개성재(middle_gate_s), 533줄
- 지도 x 586.007, y 913.054, yaw 51.0
- CARLA x 586.007, y -913.054, yaw -51.0
- via(서기 전 지나는 점, 요청 없으면 이 점만 지남) 지도 x 586.964, y 914.236, yaw 51.0: 노선 파일 88줄

## 출발 자리
- CARLA x 381.359, y -888.625, z 0.30, roll 0, pitch 0, yaw -144.18
- 출처: integration/config/s90e_seg_L.txt 1줄 주석 SPAWN_OVR(정류장 1 정문 안쪽과 같은 자리)
- 메뉴 ① 실행 줄 규민/handoff4/update_1214/docs/demo/tools_c4/demo_item_c4.sh 17줄 SPAWN_OVR도 같은 값

## 후문 구간 필수 경유점
- 지도 x 634.741, y 495.715(방향 쿼터니언 z 0.453617, w 0.891197)
- CARLA x 634.741, y -495.715
- 출처: integration/config/s90e_seg_L.txt 3줄(구간 2 양성재 -> 후문 안쪽의 경유점 칸). 빼면 구불길로 들어감

## 스프린터 치수(vehicle.mercedes.sprinter, CARLA 0.9.15)
- 축거 3.661 m: shuttle_platforms_v33k_r1_sprinter.yaml 9줄, integration/config/s75_vehicle_info_sprinter.param.yaml 10줄
- 앞 오버행 1.015 m: shuttle_platforms 10줄, s75 12줄
- 뒷축 -> 앞범퍼 4.676 m = 축거 3.661 + 앞 오버행 1.015(위 두 줄에서 셈)
- 폭 1.988 m: shuttle_platforms 15줄(s75는 바퀴 폭 1.676 11줄 + 좌우 오버행 0.156 14·15줄 = 1.988, s75 3줄 주석)
- 길이 5.915 m: shuttle_platforms 14줄(뒤 오버행 1.239는 11줄)

## 인지 출력
- 토픽 /perception/object_recognition/objects: 규민/handoff3/perception/docs/interface.md 9줄
- 형식 autoware_perception_msgs/msg/PredictedObjects: interface.md 10줄
- header.frame_id map: interface.md 25줄
- 라벨은 대부분 UNKNOWN(LiDAR 클러스터 객체는 모양 추정만 함): interface.md 82·92줄
- 속도는 0으로 나옴(UNKNOWN은 추적기 enable_motion_output 기본 false라 늘 0, 켜도 걷는 속도는 불확실 속도 깎기로 0~0.32 m/s):
  규민/handoff4/update_1209/docs/handoff_planning.md 178·210줄. 움직임 판단을 속도에 기대지 말 것

## 하지 말 것
- 동결 설정과 지도(위 파일들, frozen_list.tsv 33개)에 patch를 대거나 경계 합치기를 하지 말 것
- 고칠 일이 있으면 사본을 새 이름으로 만들어 거기서만 함. 사본 해시를 따로 적음
