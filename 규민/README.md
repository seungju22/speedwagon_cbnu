# 충북대 캠퍼스 셔틀 시뮬레이션: 맵·인지(규민)

담당: 맵, 인지, 그리고 둘을 Autoware와 이어 돌리는 실행 도구. 판단·제어(정류장 순서, 출발 조건 등)는 팀원 몫이라 이 폴더에 없음.
최종 판: 11/27에 고정한 지도와 인지 설정([handoff4](handoff4/docs/handoff/README.md)). 지도 판 이름은 도로망 v3.26, Lanelet2 v3.3zb이고 인지는 LiDAR 클러스터링.
핵심 결과:
- 순환 노선 연속 3바퀴 18/18 도착, 충돌 0([handoff4 README](handoff4/docs/handoff/README.md) '잰 결과')
- 정류장 정차 오차 앞뒤 -0.398~-0.463 m. 음수는 목표보다 덜 가서 섰다는 뜻
- 정류장 정차 오차 옆 0.032 m 이하
- 컴퓨터를 한 번 켠 채 세 바퀴를 돌았을 때 바퀴끼리 정차 위치 차이 0.056 m 이하
- OSM 원본에서 지도를 처음부터 다시 만들면 단계별 파일 28개가 고정본과 바이트까지 같음([map_reproduce.md](handoff3/docs/handoff_3/map_reproduce.md))

## 내가 한 일

날짜는 저장소에 올린 커밋 날짜.

| 날짜 | 한 일 | 결과물 | 숫자 |
|---|---|---|---|
| 10/09 | 인계 1. 캠퍼스 도로망을 CARLA 0.9.15에서 띄움 | [docs/handoff_1_README.md](docs/handoff_1_README.md) | 4노선 완주, 충돌 0 |
| 10/23 | 인계 2. v3.1 지도에서 Autoware 1.9.0으로 한 구간 자율주행 | [handoff_2_README.md](handoff2/docs/handoff_2/handoff_2_README.md) | 정류장 사이 30쌍 모두 도착(30/30), 실시간 배율 0.998([tab02](handoff3/docs/midterm_material/tab02_30pairs.md)) |
| 11/04 | 인계 3. LiDAR 클러스터링, 비 조건, 지도 재현 순서, 순환 노선, 셔틀 차종을 스프린터(CARLA 승합차 모델)로 바꿈 | [handoff3/docs/handoff_3/README.md](handoff3/docs/handoff_3/README.md) | 순환 약 3406 m, 정류장 6곳 |
| 11/04 | 중간발표 재료(발표 11/12, 재료는 10/15부터). 그림과 표 | [midterm_material/README.md](handoff3/docs/midterm_material/README.md) | 스프린터 90% 검출 거리 보행자 13 m, 차 25 m(11/04, [handoff_3 README](handoff3/docs/handoff_3/README.md) 258줄) |
| 11/28 | 인계 4. 11/27 동결 판(지도·인지·순환 실행), 시나리오 회귀 | [handoff4/docs/handoff/README.md](handoff4/docs/handoff/README.md) | 연속 3바퀴 18/18 |
| 12/11 | update_1209(12/9 시연 묶음). 시연 메뉴, 둘러보기 꾸밈 레이어, 지도·인지 완성 기준표 | [update_1209/README.md](handoff4/update_1209/README.md) | 꾸밈 물체 957개를 넣은 둘러보기 화면 평균 FPS 19.25 |
| 12/15 | update_1214. 배터리 시연, 방향키로 직접 돌아다니기, 팀원용 기준표 | [update_1214/README.md](handoff4/update_1214/README.md) | 배터리로 자율주행 한 구간 도착까지 126 s, 정차 오차 앞뒤 -0.439 m |

## 맵

![순환 노선 v3.3d](handoff3/map/docs/figs/v33d_loop.png)

그림은 11/04 판 순환 노선. 후문 안쪽 정류장은 11/14에 고리 입구 앞으로 약 85 m 옮김.

만든 길:
1. OpenStreetMap에서 캠퍼스 영역을 받고, 변환기가 버리는 태그를 고치고, 캠퍼스 경계 안 길만 남김
2. CARLA 내장 Osm2Odr로 OpenDRIVE(xodr)로 바꿈. 변환기는 그대로 쓰고, 그 앞뒤 손질(태그 고침, 경계 자르기, 급한 꺾임 고침)은 직접 짠 스크립트로 함
3. 현장에서 본 것을 넣음. 정문 4차로, 정문 섬 폭, 볼라드·차단기로 막힌 길 등. 항목마다 OSM 값과 근거를 [map_done_criteria.md](handoff4/update_1209/docs/map_done_criteria.md) '현장 반영 근거' 절에 적음
4. xodr에서 Autoware용 Lanelet2를 만듦. 판마다 만든 스크립트와 바꾼 것 목록(json)을 남김
5. 처음부터 다시 만드는 순서는 [map_reproduce.md](handoff3/docs/handoff_3/map_reproduce.md)

- 건물: 캠퍼스 경계 안 OSM 건물 157동을 회색 상자로 세움. 높이는 층수 x 4.0 m, 층수가 없으면 12.0 m로 가정
- 나무·꾸밈: 주행 때 올리는 레이어(v4.17)와, 시연에서 둘러볼 때만 올리는 더 촘촘한 레이어(v5.1f)를 따로 둠. v5.1f에는 소나무 478, 산울타리 140 등
- 정류장 6곳: 정문 안쪽, 양성재, 후문 안쪽, 도서관 남문 건너편, 도서관 북문, 개성재. 좌표는 [reference_1214.md](handoff4/update_1214/docs/handoff/reference_1214.md)

## 인지

- 방식: Autoware 1.9.0의 지면 분할 + 유클리드 클러스터링. 땅 점을 빼고 남은 점을 가까운 것끼리 묶어 물체로 봄
- 설정: LiDAR는 1초에 54.5만 점. 점 5개 이상 모인 덩어리만 물체로 셈(클러스터 최소 점 5)
- 검출 거리: 90% 넘게 잡는 가장 먼 거리. 스프린터 지붕 LiDAR, 클러스터 최소 점 5, 정지 장면에서 잼(11/04)
  - 보행자 13 m, 차 25 m, 콘 10 m([handoff_3 README](handoff3/docs/handoff_3/README.md) 258줄)
  - 같은 조건의 프리우스는 보행자 15 m, 차 25 m, 콘 13 m
- 건물·정류장 시설 점 지움: 시설 다각형 안 점을 묶기 전에 지움. 정류장 셸터 옆에 선 보행자가 셸터와 한 덩어리로 묶여 놓치던 것을 막음
  - 도서관 북문 문 구역 장면에서 보행자를 잡은 비율이 95%(78/82)에서 100%(82/82)로 오름([tab07](handoff3/docs/midterm_material/tab07_clustering.md))
- 비: 9·25 mm/h 점군 열화를 켤 수 있음([rain_model.md](handoff3/perception/docs/rain_model.md))
- 출력 토픽: /perception/object_recognition/objects. 형식은 [interface.md](handoff3/perception/docs/interface.md)
- 출력 객체는 라벨이 거의 UNKNOWN이고 속도는 0. 팀원용 설명은 [reference_1214.md](handoff4/update_1214/docs/handoff/reference_1214.md) '인지 출력'
- 알려진 한계
  - 횡단보도 보행자(B1) 첫 검출 8.67 m. 15 km/h 정지 거리 12.9 m보다 짧음
  - 키 작은 보행자(B7)는 몸 점이 적어 4.52~6.34 m에서야 잡음
  - 걷는 보행자 추적 속도가 0~0.32 m/s로만 나옴(정답 1.2 m/s). 그래서 추적 속도를 끄고 보행자 구간을 10 km/h로 둠

시나리오별 결과는 [perception_scenarios.md](handoff4/update_1209/docs/perception_scenarios.md).

## 통합 주행·시연 결과(동결 판)

- 순환: 11/26과 11/27에 한 바퀴 6/6. 연속 3바퀴는 정류장 18곳 모두 도착
- 3바퀴 동안 바퀴가 인도에 걸린 적도, 없는 물체 때문에 선 적도 없음
- 정차 오차: 앞뒤 -0.398~-0.463 m, 옆 0.032 m 이하. 팀 기준은 ±1~1.5 m(팀 계획 발표 10/8)
- 재현성: 컴퓨터를 다시 켜지 않고 세 바퀴를 돌았을 때 바퀴끼리 차이가 걸린 시간 8 s 이하, 정차 앞뒤 0.056 m 이하
- 실시간 배율: 0.945~0.979. 1이면 시뮬레이션이 실제 시간과 같은 빠르기로 돎
- 배터리 시연(12/14): 자율주행 한 구간 도착까지 126 s, 정차 오차 앞뒤 -0.439 m, 옆 0.023 m. 충돌, 연석 닿음, 까닭 없는 정지 모두 0
- 직접 돌아다니기 FPS 25~27. 시연 한 벌(CARLA 켜기, 자율주행 한 구간, 직접 돌아다니기 5분)에 배터리 약 17 %

출처는 [handoff4 README](handoff4/docs/handoff/README.md), [update_1214 README](handoff4/update_1214/README.md).

## Autoware에서 찾은 문제와 원인

중간발표 때 받은 요청대로 문제마다 원인을 기록으로 가려 둠. Autoware 모듈 안쪽 문제라 지도·인지 설정으로는 못 고침. 원인과 근거만 남김.

1. 계획 컨테이너가 새 경로를 받을 때 죽음
   - 11/27까지 런치 로그 기준 10번. 주행 중 다섯은 모두 behavior_planning_container가 새 경로를 받는 순간
   - ROS 2 내부 오류가 나고 프로세스가 스스로 꺼짐
   - 메모리 탓은 아니라고 봄. 커널의 메모리 부족 종료 기록이 없음. 그 프로세스 메모리도 379에서 394 MiB로 거의 그대로였음
   - 근거 [handoff_planning.md](handoff4/update_1209/docs/handoff_planning.md) 10절
2. UNKNOWN 물체 속도가 0으로 고정됨
   - 클러스터로 잡은 물체는 종류를 모르는 UNKNOWN 라벨 하나뿐임. Autoware 추적기는 기본 설정에서 이 라벨의 속도를 내보내지 않음
   - 켜도 추적기 코드 안의 고정값(polygon_tracker 소스 상수) 때문에 걷는 속도가 0 근처로 깎임. 설정만으로는 못 고침
   - 근거 handoff_planning.md 9·11절, [perception_scenarios.md](handoff4/update_1209/docs/perception_scenarios.md) 알려진 한계
3. 목표 4.5~6 m 앞에서 서는 쌍
   - 쌍 11(도서관 남쪽 -> 정문 안쪽 남동)과 쌍 21(양성재 북서 -> 정문 안쪽 남동). 쌍 11은 네 번 모두 섬. 21은 다섯 번 중 두 번만 도착
   - 지도에서 목표 자리를 옮겨 봤지만 선 자리가 같았음. 지도 쪽 원인은 아님
   - 근거 [handoff4 README](handoff4/docs/handoff/README.md) '알려진 문제'

## 못 한 것과 한계

- 돌발 대응: 돌발 시나리오 회차 19번 중 '움직이는 중 충돌'이 없는 회차가 9번(9/19 = 47%). 팀 목표 80%(팀 계획 발표 10/8)에 못 미침
  - 움직이는 중 충돌: 첫 닿음 때 셔틀이 0.5 m/s 이상. 그보다 느리면 정지 중 닿음으로 셈([perception_scenarios.md](handoff4/update_1209/docs/perception_scenarios.md) 60줄)
  - 셈에 넣은 시나리오(발표 자료 표, 시험 기록은 로컬 보관): B2 무단횡단, B3 주차 차 뒤에서 나옴, B7 키 작은 보행자, B8 가로수 옆 보행자, D6 교차로 가로지르는 차, E1 비 오는 날 무단횡단
  - 원인 나눔: B7은 인지 쪽(몸 점 적음). B8·D6는 물체를 일찍 잡았는데 계획이 늦게 섬
- 30쌍 실제 주행: 최종 지도(도로망 v3.26)에서는 28쌍 도착. 쌍 11·22는 한 번도 못 갔고, 쌍 21은 다섯 번 중 두 번만 도착
  - 표의 30/30(10/23)은 v3.1 지도에 CARLA 정답 객체를 쓴 조건이라 다름
- 같은 시나리오 10번 되풀이는 안 잼
- 메모리: 동결 판 시연 설정으로 돌면 주행 중 가용 메모리가 1.4~2.4 GiB(노트북 가용 12.7 GiB)

## 폴더 안내

- handoff4/: 최종 판. update_1209/, update_1214/는 그 뒤에 더한 것
- 인계 README 최신 판: handoff4/update_1209/docs/handoff/README.md(시나리오 B6 다시 잰 값 포함)
- handoff3/, handoff2/: 지난 판. 설치할 때는 handoff2, handoff3, handoff4 순서로 같은 자리에 깜. 뒤의 것이 앞의 것을 덮음
- handoff3/docs/midterm_material/: 중간발표 그림·표
- docs/handoff_1_README.md: 인계 1. docs/README_v1.md: 이 README의 첫 판
- maps/, scripts/, tests/, data/: 인계 1 때의 지도 파일과 스크립트

## 동결 판 실행

스크립트가 ~/campus_mobility_sim을 기준으로 씀. 그래서 저장소를 받은 뒤 [update_1214 README](handoff4/update_1214/README.md) '깔기' 순서대로 묶음을 그 자리에 복사해야 함. 그다음 CARLA를 띄우고 순환 한 바퀴를 돌림.

    ~/carla/CARLA_0.9.15/CarlaUE4.sh -RenderOffScreen -quality-level=Low &
    cd ~/campus_mobility_sim && bash docs/handoff/run_frozen.sh my_run1 world
    cat integration/logs/handoff/sum_my_run1.txt

## 용어

- 판 이름: 지도를 고칠 때마다 새 이름으로 남김. 도로망은 v3.26처럼, Lanelet2는 v3.3 뒤에 글자를 붙임(v3.3zb)
- 동결 판: 11/27에 고정한 지도·설정 묶음. 파일 33개의 해시를 handoff4/map/maps/frozen_1127.sha256에 적음
- 쌍: 승강장 두 곳을 잇는 출발·도착 한 짝. 30쌍으로 노선 전체를 시험함
- 순환: 정류장 6곳을 차례로 도는 한 바퀴(구간 6개)
- 레이어: 도로 밖에 세우는 건물·나무·꾸밈 물체 묶음. 주행용과 둘러보기용이 따로 있음
- 시설 다각형: 인지에서 점을 지울 건물·정류장 시설 자리
- 턱: 바퀴가 차로 밖 인도 면에 걸린 순간. 턱 0이면 한 번도 안 걸림

## 데이터 출처

지도 데이터는 OpenStreetMap에서 가져왔음.
ODbL 1.0을 따르고, 여기 있는 xodr도 같은
라이선스가 적용됨. 일부 그림의 지도 배경도
OSM임.

© OpenStreetMap contributors
