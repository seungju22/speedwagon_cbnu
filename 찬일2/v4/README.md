# v4: 셔틀 loop8 (CARLA) + 엘리베이터식 버튼 패널

`v3/shuttle_v2_loop7.py` 를 CARLA 위 Autoware 로 옮기고 정류장을 6개로 늘린 판.

## 바뀐 것
- 정류장 6개 (팀 노선 파일 `campus_mobility_sim/map/data/routes/circulation_v33d_r1.yaml`)
  `1 정문 → 2 양성재 → 3 후문 → 4 도서관남문 → 5 도서관북문 → 6 개성재 → 1 …` (실제로 도는 순서)
  구간 거리(m): 395.5 / 1051.1 / 544.9 / 486.1 / 484.0 / 444.6, 한 바퀴 3406.1
- 버튼 패널 (웹): 노드가 `http://localhost:8765` 를 띄움
  - 정류장 호출 버튼 6개, 차 안 도착지 버튼 6개, 문열림, 문닫힘, 하차벨
  - 문열림: 정차 중이면 연장(누르고 있으면 계속 열림), 문 닫고 대기 중이면 다시 엶, 주행 중엔 무시
  - 문닫힘: 정차 중이면 바로 닫고 다음 할 일로 출발 (문열림을 누르고 있으면 무시)
  - LED 표시기(다음 정차/정차 중/남은 초), 문 상태, 노선 개략도와 셔틀 위치, 안내 로그
- CARLA 화면에 정류장 이름·상태와 셔틀 상태 글자 표시 (`world.debug`, RViz 대신)
- `DWELL_SEC` 3 → 5초 (패널 누를 여유)
- 터미널 입력도 그대로 + `open` / `close`

## 실행
```bash
# 터미널 A: CARLA 서버를 띄운 뒤
bash ~/campus_mobility_sim/shuttle_carla_up.sh      # "준비 끝" 이 나올 때까지
# 터미널 B
bash 찬일2/v4/shuttle_carla_run.sh                  # 컨테이너 i1_aw 안에서 노드 실행, 브라우저로 패널 열림
# (선택) 터미널 C: 차 따라가는 카메라
~/campus_mobility_sim/.venv-carla/bin/python ~/campus_mobility_sim/follow_cam.py
```
- 휴대폰으로 누르기: `SHUTTLE_UI_HOST=0.0.0.0 bash shuttle_carla_run.sh` → `http://<노트북 IP>:8765`
- CARLA 글자 표시 끄기: `SHUTTLE_CARLA_DRAW=0`
- 호스트 ROS 로 돌리기: `MODE=host bash shuttle_carla_run.sh`

## 좌표
지도 좌표 (x, y) ↔ CARLA (x, −y), yaw 부호 반대. 예) 정문 정차 (379.257, 886.011) ↔ shuttle_carla_up.sh 출발 자리 (379.399, −885.908)
