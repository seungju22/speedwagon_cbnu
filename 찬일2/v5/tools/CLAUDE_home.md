# speedwagon 셔틀 — Claude Code 인수인계 (찬일 데스크탑, 2026-12-15)

이 파일은 tools/setup_remote.sh 가 ~/speedwagon_cbnu/CLAUDE.md 로 복사한다 (GitHub 에는 안 올라감).
사용자는 대부분 밖에서 폰 Remote Control 로 지시한다. 화면은 가끔 문라이트로 본다.
답은 한국어로. 사용자는 찬일 (판단·경로계획 담당). 팀: 규민 = 지도·인지, 성주 = 제어(안전 감시).

## 프로젝트
- 충북대 캠퍼스 자율주행 셔틀. CARLA 0.9.15 + Autoware 1.9.0 (docker 컨테이너 `i1_aw`), 차는 스프린터
- 저장소: github.com/seungju22/speedwagon_cbnu (main). 찬일 코드 = `찬일2/v5/` (최신), 옛판 v2~v4
- 규민 인계 파일은 `~/campus_mobility_sim` 에 복사돼 있음 (handoff2·3·4). 동결 지도: 도로망 v3.26, Lanelet2 v3.3zb, 승강장 v33k
- 성주 원본: `성주/v2/`. 성주 12/14 CARLA 통합 시험 결과: `성주/v2/docs/carla_1214/README.md`

## v5 구조 (먼저 읽을 것: 찬일2/v5/README.md, 찬일2/v5/control/README.md, 찬일2/v5/INTERFACE.md)
- `shuttle/core.py` 판단 로직(ROS 모름): 호출·도착지·하차벨·문·비상정지, 막힘 감지(free_t), 유턴 판단(도서관 모서리 하나),
  목표 7 m 안 6초 정지 = 도착(arrive_near), 계획 출력 3초 끊김 = 멈춤, 경로 변경 최소 4초, 구간 경유점(양성재→후문 T자 삼거리)
- `shuttle_v5.py` ROS 노드, `control/safety_supervisor.py` = 성주 안전 감시 통합판 (속도 제한 유일 발행, max_velocity_candidates,
  판단 정지 요청 /shuttle/judgement/hold, 상태 /shuttle/safety/state). 탑승 중에도 15 km/h (12/14 결정)
- 실행: 터미널 A `WORLD=1 bash 찬일2/v5/frozen_up.sh` ("준비 끝"까지) → 터미널 B `bash 찬일2/v5/run_all.sh` → 패널 http://localhost:8765
- 패널 API: GET /api/state?since=N, POST /api/cmd {"cmd": call|call_cancel|dest|dest_cancel|bell|open|close|estop|resume|retry, "stop": "1"~"6"}
  정류장 1 정문, 2 양성재, 3 후문, 4 도서관남문, 5 도서관북문, 6 개성재
- 성주 가상 장애물: `docker exec -u 1000:1000 i1_aw bash -c "source /opt/autoware/setup.bash; ros2 topic pub -1 /safety_supervisor/cmd std_msgs/msg/String \"{data: 'inject static 25'}\""`
- 자동 시연+녹화: `~/campus_mobility_sim/.venv-carla/bin/python 찬일2/v5/tools/auto_demo.py` → `~/auto_demo_<시각>/` (demo.mp4, result.txt, progress.txt, shuttle/ 기록, summary.md)
- 기록 요약: `python3 찬일2/v5/tools/log_summary.py <jsonl>`
- 시험: `cd 찬일2/v5 && python3 -m pytest -q tests` (59개, CARLA 없이), 가짜 시뮬레이터 `python3 sim_panel.py --control`
- 끄기: B Ctrl+C, A Ctrl+C, `bash 찬일2/v4/demo_down.sh` (그 전에 `docker cp i1_aw:/tmp/shuttle ./shuttle_logs`)

## 12/15 상태
- 아침에 차 안 버튼 고침(출발 직전 문열림·그 정류장 호출·도착지 = 문 다시 엶, 정류장 대기 중 하차벨 = 여기서 내림, 문닫힘 안내).
  이 판은 노트북에 zip 으로 풀었고 **GitHub 에는 아직 안 올라감** (tools/auto_demo.py, log_summary.py, carla_oncoming.py 도)
- 자동 시연을 한 번 돌려 둠 (07:20쯤) → 결과 확인할 것: `~/auto_demo.log`, `~/auto_demo_*/result.txt`
- 12/15 아침 추가: tools/run_once.sh (한 번에 실행·끄기), auto_demo.py 는 끝나면 CARLA·Autoware 끔(--keep 이면 안 끔),
  run_v5.sh 는 터미널 없이도 뜸(-it 자동 판단)
- 자동 시연의 장애물·보행자(장면 3)는 성주 감시 안의 가상 물체라 CARLA 화면엔 안 보임. 유턴 맞은편 차(장면 4)만 CARLA 실제 차
- 결정: 2대 운행은 반대 방향이 실제로 될 때만(규민 확인 필요), 아니면 1대. 목표 앞 정지 7 m·6초. README 는 나중에 한 번에 정리

## 할 일 (우선순위)
1. 자동 시연 결과 확인 → ❌ 장면 원인 찾기 (progress.txt 시각으로 demo.mp4 에서 ffmpeg 로 화면 뽑아 보기, shuttle/*.jsonl 대조)
2. 고친 뒤 `pytest` → CARLA 재시연
3. CARLA 화면에 보이는 장애물 장면 (규민 `integration/scenario/dart_out.py --road 1415 --s 45`, obstacles.py 활용)
4. 되면 GitHub 에 올림: `git add 찬일2/v5 && git commit && git push` (main 직접, 성주·규민 폴더는 건드리지 않음)
5. 발표 자료용: log_summary 표, 시연 영상 자르기

## CARLA·Autoware 켜고 끄기 규칙 (중요)
- 시험·시연은 **`nohup bash 찬일2/v5/tools/run_once.sh > ~/run_once.log 2>&1 &`** 로 돌린다:
  CARLA+Autoware 켜기 -> 판단+안전 감시 -> 자동 시연(녹화) -> 기록 꺼내기 -> **CARLA·Autoware 끄기** 까지 혼자 함 (40~60분).
  진행은 `tail -n 30 ~/run_once.log`, 결과는 `ls -dt ~/auto_demo_* | head -1` 폴더의 result.txt / summary.md / demo.mp4
  고를 것: SCENES=1,2,4,5 (장면), NO_RECORD=1, KEEP=1 (안 끔)
- **시험이 끝나면 항상 끈다** (`bash 찬일2/v4/demo_down.sh`). 사용자가 "켜 둬", "문라이트로 보는 중"이라고 할 때만 켜 둔다.
  켜 둔 채로 대화를 끝내지 말 것. 끝내기 전에 `pgrep -f CarlaUE4; docker ps` 로 꺼졌는지 확인
- 손으로 단계별로 할 때: `frozen_up.sh` 는 `nohup ... &` 로 띄우고 로그에서 "준비 끝"을 기다린 뒤 `run_all.sh` 도 `< /dev/null` 붙여 백그라운드로.
  버튼은 curl 로 패널 API 에 보냄
- 화면 확인: X11 이면 `ffmpeg -f x11grab -video_size $(xdpyinfo | awk '/dimensions/{print $2}') -i $DISPLAY -frames:v 1 /tmp/screen.png` 로 찍어서 봄
- 사용자 확인이 필요한 결정(코드 동작을 바꾸는 판단, 지우기, GitHub 올리기)은 물어보고, 나머지는 알아서 진행

## 주의
- 성주·규민 폴더 파일은 고치지 말 것 (필요하면 찬일2/v5 안에 사본)
- 패널 창에 포커스 있을 때 스페이스바 = 비상정지
- 지울 때(rm, docker rm, git reset)는 먼저 물어볼 것
