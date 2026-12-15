# update_1214

전체 요약은 규민/README.md.

12/14 배터리 시연 묶음. update_1209 뒤에 바뀐 것과 새로 만든 것을 모음. handoff4·update_1209의 기존 파일은 덮지 않음.

## 든 것
- 메뉴 c4: docs/demo/demo_menu_c4.sh. 메뉴의 동그라미 번호는 시연 항목 번호임(① 자율주행, ⑤ 정해진 길 둘러보기, ⑦ 직접 돌아다니기)
  - 12/9 메뉴 c3에 ⑦을 더한 판. 발표 차례는 ① 다음 ⑦이고 ⑤는 예비
- 메뉴 도구: docs/demo/tools_c4/
  - explore_c4.py: ⑦ 직접 돌아다니기(방향키 운전·걷기·하늘). Autoware 없이 CARLA만 씀
  - 사전 확인·준비·항목 실행 도구 다섯(precheck_c4.sh·demo_prep_c4.sh·demo_item_c4.sh·run_scn_c4.sh·common_c4.sh). 12/9 메뉴 도구(tools_c2)를 배터리로도 돌게 한 사본
  - batlog_c4.sh: 배터리·전력·가용 메모리를 10 s마다 적음
- 주행 실행: integration/docs/tools/s112_run_loop_scn.sh. 배터리로도 회차를 돌 수 있게 한 판
  - 앞 판(s106_run_loop_scn.sh)과 다른 점은 하나뿐임. 환경 변수 PW_ALLOW_BAT=1을 주면 전원선이 없어도 회차를 막지 않음
- 문서: docs/demo/BATTERY_1214.md(발표 전 체크·순서·키), docs/demo/SHORTCUTS_1214.md(단축 명령 바뀐 것), docs/handoff/reference_1214.md(팀원용 기준표: 정류장 6곳·경유점·출발 자리·스프린터 치수·인지 출력)
- 앞 묶음에 빠져 있던 보조 파일 11개. 메뉴 c3·c4가 부름
  - 실행 도구: integration/docs/tools/s58_monitor.sh·s85_draw_lines.py·s89_chase_cam.py, integration/config/s89_camera_pp.json
  - 정류장 좌표: integration/logs/s90a/check/stops_v33k.json. 차 시점 카메라가 읽음. 노선 파일 6곳과 같은 값
  - 지도: map/data/layers_v415/buildings_list_s94.json, map/docs/logs/s42_road_way.csv, map/maps/frozen_1209.sha256
  - 시나리오: perception/scenarios/scenarios_v5.json·scn_batch_s97.py·scn_run_s97.py
- 시나리오 실행에 더 필요한 것 3개: perception/scenarios/scn_geom.py·scn_eval.py·data/route_v33v.json
- route_v33v.json은 메뉴 ②~④(보행자 돌발 같은 인지 시나리오)에서 물체를 놓을 자리를 정할 때 씀
- scn_geom.py 사본은 안에 적힌 작업 폴더 경로만 홈 폴더 기준(~/campus_mobility_sim)으로 바꿈
- 코드 사본은 주석과 안내 문자열의 낱말만 고침. 동작은 같음

## 깔기
저장소의 묶음을 이 순서로 같은 자리에 복사함. 뒤의 것이 앞의 것을 덮음. 스크립트가 ~/campus_mobility_sim을 기준으로 씀.

    cp -r 규민/handoff2/. ~/campus_mobility_sim/
    cp -r 규민/handoff3/. ~/campus_mobility_sim/
    cp -r 규민/handoff4/. ~/campus_mobility_sim/
    cp -r 규민/handoff4/update_1209/. ~/campus_mobility_sim/
    cp -r 규민/handoff4/update_1214/. ~/campus_mobility_sim/

- CARLA 0.9.15, .venv-carla(carla==0.9.15, numpy, shapely, pygame), Autoware 이미지는 규민/handoff2/docs/handoff_2/handoff_2_README.md를 따름
- 글꼴: /usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc(없으면 기본 글꼴로 뜨고 한글이 깨질 수 있음)

## 실행 순서
메뉴(① 자율주행 뒤 ⑦ 직접 돌아다니기):

    cd ~/campus_mobility_sim && bash docs/demo/demo_menu_c4.sh

- 0: 미리 띄우기. CARLA, 메모리 감시, 전원 기록을 켜고 주행용 캠퍼스 월드(v5.0)를 올린 뒤 ①을 준비함. 약 3분 반
- 1: ① 정문 안쪽에서 양성재 정류장까지 자율주행. 누른 뒤 결과까지 173 s
  - 끝나면 메뉴가 Autoware를 내리고 둘러보기용 월드(v5.1f)를 올림. 약 90 s
- 7: ⑦ 직접 돌아다니기. 창을 한 번 누르고 방향키. 끝은 Esc. 키 표는 BATTERY_1214.md
- 9: 다 끄기

⑦만 할 때는 Autoware 없이 CARLA만 씀. CARLA를 따로 띄우고 캠퍼스 월드를 올린 뒤 아래를 부름. 월드를 올리는 명령은 handoff_2_README.md 53줄(load_campus_world.py)에 있음.

    cd ~/campus_mobility_sim && .venv-carla/bin/python docs/demo/tools_c4/explore_c4.py
    # --selftest 면 60 s 자가 시험, --res 960x540 --scale 1.333 이면 작은 창

## 저장소에서 깐 컴퓨터에서 다른 점
- 메뉴 0의 사전 확인(precheck_c4.sh)이 고정 파일의 해시를 견주는데, 저장소판에서는 두 줄이 BAD(해시 다름)로 나와 멈춤
  - 동결 11/27 묶음은 33개 중 32개만 해시가 맞음(32/33). map/data/layers_v417/layers_v417_ground.json은 올릴 때 로컬 경로 한 줄을 지운 사본이라 다름
  - 꾸밈 고정 12/9 묶음은 67개 중 41개만 맞음(41/67). 12/9에 고정한 시연 메뉴·꾸밈 파일 묶음임. 맞지 않는 것은 문장을 다듬은 .md 사본과, 저장소에 올리지 않은 docs/demo/tools_c/
  - 그래서 저장소판에서는 ⑦을 위 'explore_c4.py 바로 부르기'로 띄움. 메뉴 코드는 이 노트북과 같게 둠
- 단축 명령(cbnu-…)과 바탕화면 아이콘은 이 노트북 전용이라 넣지 않음(SHORTCUTS_1214.md)

## 배터리 시험(12/14, 이 노트북, 한 부팅에 CARLA 한 번)
- ① 출발에서 도착까지 126 s(메뉴 누른 뒤 결과까지는 173 s). 전원선을 꽂았을 때(AC)와 같음
  - 정지 오차: 배터리 앞뒤 -0.439 m·옆 0.023 m, AC 앞뒤 -0.428 m·옆 0.026 m
  - 충돌, 연석 닿음, 까닭 없는 정지(헛정지) 모두 0
- ⑦ FPS 25~27, 1 s 최저 12~13
  - 자가 시험 평균 26.97·최저 12, 직접 운전 94 s 평균 25.44·최저 13. 최저는 1초 단위로 센 FPS 가운데 가장 낮은 값
- 한 벌(CARLA 켜기 + ① + ⑦ 5분)에 배터리 약 17 %
  - 11분 20초 동안 80에서 66 %로 내려감. 평균 46.5 W
- 시작 배터리 54 % 이상. 시연 두 벌 몫(17 % x 2)에 여유 20 %를 더한 값이고, 기다리는 시간은 안 넣음
  - 배터리가 20 % 밑이면 절전 프로필로 바뀌어 느려짐(11/27 기록)
- 가용 메모리 최저 2,078 MiB(① 주행). 멈춤 기준인 1 GiB 밑으로 내려간 적 0, 멈춤 0

## 넣지 않은 것
- 현장 사진, 로그·bag·영상·화면 저장, 내부 보고서
- 단축 명령·.desktop 파일
