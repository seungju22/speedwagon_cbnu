# 손으로 켜는 명령어 한 장(지도·인지 파트, 작업 109 판, 꾸밈 고정 12/9)

터미널에서 직접 칠 명령만 모음. 메뉴(demo_menu_c3.sh)를 거치지 않음.
109에서 정한 것: 둘러보기 기본 판 v5.1f, 대체 판 v5.1e(v5.1f 둘러보기가 끊기면 world3.sh v51e로 다시 올림). 같은 부팅(108) v5.1e 평균 21.30·1 s 최저 15, v5.1f 19.25·11. 이 장과 world·world2·world3은 꾸밈 고정 12/9 묶음(docs/handoff/frozen_list_1209.tsv)
108에서 바뀐 것: 둘러보기 기본 판 v5.1f(world3.sh v51f, world2.sh는 그대로). world3.sh v51f는 손으로 쳐 보지 않음(메뉴 c3의 같은 단계로 잼).
107에서 바뀐 것: 둘러보기 기본 판 v5.1e(world2.sh v51e), A 뒤 메뉴 c2 0 번이 감시를 켬. world2.sh v51e는 손으로 쳐 보지 않음(메뉴 c2의 같은 단계로 잼).
A는 작업 106(12/05, 재부팅 뒤 첫 CARLA)에서 이 장의 명령 그대로 쳐서 확인함(integration/docs/s106_report.md 2절). 둘러보기 명령에 사진 자리(--shots) 하나 더함.
B는 손으로 쳐 보지 않음. 시간은 메뉴로 잰 같은 단계 값과 지난 기록이고 출처를 붙임.

## 0. 늘 먼저
- 충전기 꽂기, 재부팅, 브라우저 닫기
- 가용 메모리 10 GiB 넘는지: `free -g`  (available 칸)
- 터미널 두 개를 씀. 터미널 1 = CARLA, 터미널 2 = 나머지

## A. 'CARLA 맵만 보여 달라'
1. 터미널 1에서 CARLA를 창이 보이게 켬
   `cd ~/carla/CARLA_0.9.15 && ./CarlaUE4.sh -quality-level=Low`
   - 정상: CARLA 창이 뜨고 기본 마을(Town10)이 보임. 터미널에 줄이 몇 개 나오고 멈춤
   - 시간: 응답까지 9 s(106, 창 모드 10:32:23 -> 10:32:32)
   - 메모리: 창 모드는 화면을 그려 가용이 많이 줆. 106 띄우기 전 11,266MiB -> 띄운 뒤 5,517MiB -> 월드 올린 뒤 3,802MiB
2. 터미널 2에서 캠퍼스 월드와 레이어 올림(셋 중 하나)
   `cd ~/campus_mobility_sim && bash docs/demo/manual/world3.sh v51f`  둘러보기 기본(108: v5.1e + 다듬은 산울타리·가운데 숲 소나무·잔디 판·N13 앞 잔디와 표석, 957개)
   - v51f 시간: 메뉴 c3 같은 단계 59 s(108, 화면 없는 CARLA). 둘러보기 FPS 평균 19.25·1 s 최저 11(108)
   `cd ~/campus_mobility_sim && bash docs/demo/manual/world3.sh v51e`  대체 판(v5.1f가 끊길 때, 109 결정). world3.sh 안 v51e 갈래는 world2.sh v51e와 같은 줄(손으로 안 쳐 봄)
   `cd ~/campus_mobility_sim && bash docs/demo/manual/world2.sh v51e`  지난 둘러보기 판(107: v5.1d + 정문 진입로 소나무 숲·산울타리·잔디·은행나무 121개)
   - v51e 시간: 메뉴 c2 같은 단계 58 s(107, 화면 없는 CARLA). 둘러보기 FPS 평균 19.42·1 s 최저 12(107)
   `cd ~/campus_mobility_sim && bash docs/demo/manual/world.sh v51d`  지난 둘러보기 판(길에서 보이는 네 동 외벽)
   `cd ~/campus_mobility_sim && bash docs/demo/manual/world.sh v50`   주행용(건물 회색)
   - 정상: 줄이 '월드 올림 -> 바닥·나무 -> 레이어 -> 건물 -> 끝'으로 나옴. CARLA 창 화면이 캠퍼스로 바뀜(처음엔 땅만, 차츰 나무·건물)
   - 시간: v51d 45 s(106, 10:32:35 -> 10:33:20). actor 18,703 개, 실패 0(105b 메뉴 v5.1d와 같은 수)
   - v50은 106에서 손으로 치지 않음(메뉴의 같은 단계 v5.0 37~39 s, 106)
   - 안에서 하는 일은 파일 첫 줄 주석에 있음(도로망 v3.26 월드 -> 바닥·나무 -> v4.14 -> v4.17 -> 건물)
3. 터미널 2에서 둘러보기 켜기
   `.venv-carla/bin/python integration/docs/tools/s104_tour.py --shots integration/logs/manual/tour_shots`
   - 106 고침: --shots를 빼면 사진이 작업 104 기록 폴더의 tour_shots에 쌓임. 106에서 한 번 그렇게 됐고 6장을 작업 106 기록 폴더(manualA/tour_shots)로 옮김
   - 정상: 'CBNU 둘러보기 길' 창(1280x720)이 뜸. 창을 누르고 Space = 시작, Esc = 끝
   - 사람 눈높이로 정문 -> 진입로 -> N2 -> N13 -> 중앙도서관. 위 왼쪽에 시간·FPS, 아래에 건물 이름
   - 시간: 창 뜸부터 끝까지 137 s, 길 134.6 s, FPS 평균 22.98, 1 s 최저 15(106, 창 모드 CARLA, Autoware 없음)
   - 106에서는 Space를 사람 대신 XTest 도구(docs/demo/tools_c/demo_xkey.py)로 누름. 창 뜬 뒤 2.6 s
   - CARLA 창 안에서 마우스(오른쪽 버튼 누른 채)·W A S D로 직접 돌아봐도 됨(CARLA 기본 관전 카메라)
4. 끄기
   - 둘러보기: 창에서 Esc
   - CARLA: 터미널 1에서 Ctrl+C. 안 꺼지면 CARLA 창 닫기
   - 확인: `ps -eo pid,comm | grep -i carla`가 아무것도 안 나와야 함
   - 106: 터미널 대신 띄울 때 적은 PID(CarlaUE4-Linux)에 SIGINT(Ctrl+C와 같은 신호). 3 s 안에 꺼짐, 남은 CARLA·inhibit 0
5. A 뒤에 끄지 않고 메뉴로 넘어가도 됨(106에서 함)
   - 창 모드 CARLA를 그대로 두고 `bash docs/demo/demo_menu_c3.sh`의 0 번을 누르면 메뉴가 'CARLA 이미 떠 있음'으로 받고 월드를 다시 올림
   - 107 c2: CARLA가 이미 떠 있어도 0 번이 화면 막기와 감시(memguard·시간 상한·memrec, memrec는 AC도 적음)를 켬. 가짜 실행으로만 확인(107 2절). c 판(demo_menu_c.sh)은 CARLA를 띄울 때만 켬
   - 창 모드 + Autoware는 가용이 더 낮음: ② 주행 중 최저 1,394MiB(106, 화면 없는 105b는 2,053~2,270MiB). 멈춤 기준 1 GiB 위

## B. 'CARLA + Autoware로 한 구간 돌려 달라'
1. 터미널 1에서 CARLA(화면 없이, 메모리 덜 씀)
   `cd ~/carla/CARLA_0.9.15 && ./CarlaUE4.sh -RenderOffScreen -quality-level=Low`
   - 창은 안 뜸. 약 10~15 s 뒤 준비(작업 105b 미리 띄우기 기록: CARLA 띄움 15:51:28 -> 응답 15:51:40)
2. 터미널 2에서 동결 판으로 달리기
   - CARLA를 새로 띄운 뒤 처음: `cd ~/campus_mobility_sim && bash docs/handoff/run_frozen.sh <회차 이름> world`
   - 같은 CARLA에서 두 번째부터: `bash docs/handoff/run_frozen.sh <회차 이름>`  (world 빼면 월드를 다시 안 올림)
   - 회차 이름은 영문·숫자(예 m1). 기본은 순환 6구간 한 바퀴(정문 안쪽 출발), 약 20분(어림: 99c 3바퀴 회차 15:40:52~16:45:51, 기동 포함 3,899 s)
   - 한 구간만: `LOOP_SEGS=docs/demo/tools_c2/plans/segs_L1.txt bash docs/handoff/run_frozen.sh m1` (정문 안쪽 -> 양성재, 주행 125~126 s, 99c)
   - 정상: 끝에 '끝: 요약 ... sum_<회차>.txt' 줄
3. 결과 자리
   - 요약 integration/logs/handoff/sum_<회차>.txt (구간 도착·걸린 s·정차 오차)
   - 회차 전 확인 integration/logs/handoff/preflight_<회차>.txt, 기동 확인 startchk_<회차>.txt
   - 전체 기록 integration/logs/i5_run_<회차>.log
4. 컨테이너가 죽었을 때(요약에 toolfail, 또는 `docker ps`에 i1_aw 없음)
   - 남은 컨테이너 내리기: `docker stop -t 60 i1_aw`
   - 같은 CARLA로 다시: `bash docs/handoff/run_frozen.sh <새 회차 이름>` (world 없이). 기동 약 2~3분(작업 105b 준비 125 s 안팎)
   - CARLA까지 죽었으면(터미널 1이 끝남): CARLA부터 다시 켜고 world 붙여서

## C. 막혔을 때 확인 셋
1. 전원: `cat /sys/class/power_supply/ADP1/online`  -> 1이어야 함(0 = 배터리)
2. 가용 메모리: `free -m`  -> available 1,000 MiB 밑이 30 s 이어지면 멈춤 기준(규칙 3). 주행 중 1,400~2,400은 보통(99c)
3. 남은 프로세스: `ps -eo pid,comm | grep -i carla`와 `docker ps`

## 다 끄는 법(띄운 순서 반대로)
1. Autoware: `docker stop -t 60 i1_aw`
2. CARLA: 터미널 1에서 Ctrl+C. 백그라운드로 띄웠으면 띄울 때 적어 둔 PID로 `kill -INT <PID>`
   - PID를 모르면 `ps -eo pid,comm | grep CarlaUE4-Linux`로 보고 그 PID 하나에 `kill -INT`
3. 메뉴로 띄웠으면 메뉴의 9 번(적어 둔 PID로 다 끄고 화면 꺼짐 값을 되돌림). 106에서 9 번과 같은 도구로 3 s
   - 107: 9 번 대신 `DEMO_OUTD=s107 bash docs/demo/tools_c2/down_c2.sh`로 CARLA만 내리고 감시는 guards.env PID로 끔(화면 막기는 세션 끝까지 둠)
4. 확인: CARLA 0, `docker ps` 빈 줄
