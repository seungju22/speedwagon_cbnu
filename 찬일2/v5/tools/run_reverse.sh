#!/bin/bash
# 반대 방향 한 바퀴 전용 (12/15). 정방향 시연(run_once.sh)과 섞이지 않게 따로 둠
# 한 번에: CARLA·Autoware 켜기 -> 판단(반대 방향)+안전 감시 -> 한 바퀴(녹화) -> 기록 꺼내기 -> CARLA·Autoware 끄기
#
#   bash ~/speedwagon_cbnu/찬일2/v5/tools/run_reverse.sh                   # 문라이트로 보면서
#   nohup bash ~/speedwagon_cbnu/찬일2/v5/tools/run_reverse.sh > ~/run_reverse.log 2>&1 &   # 두고 갈 때
#   결과: ~/reverse_lap_<시각>/result.txt, demo.mp4, summary.md
#
# 고를 것 (환경 변수)
#   WORLD=1 (기본, 건물·나무 레이어)   KEEP=1 (끝나도 안 끔)   NO_RECORD=1 (녹화 안 함)   READY_MIN=20
# 이미 CARLA·Autoware 가 떠 있으면 끄지 않고 그대로 씀 (Autoware 다시 띄우는 시간 아낌)
# 멈추기: Ctrl+C -> 끄기까지 함 (KEEP=1 이면 안 끔)
V5=$(cd "$(dirname "$0")/.." && pwd)
DOWN="$V5/../v4/demo_down.sh"
PY=~/campus_mobility_sim/.venv-carla/bin/python
LOG=~/run_reverse_logs; mkdir -p $LOG
T=$(date +%m%d_%H%M%S)
say(){ echo "[$(date +%H:%M:%S)] $*"; }
cleanup(){
  [ -n "$RA" ] && kill -INT $RA 2>/dev/null
  if [ "${KEEP:-0}" != 1 ]; then say "CARLA·Autoware 끄는 중"; bash "$DOWN"; fi
  [ -n "$FU" ] && kill $FU 2>/dev/null
}
trap 'say "중간에 멈춤"; cleanup; exit 1' INT TERM

if curl -s -o /dev/null localhost:8765/api/state; then
  say "판단·버튼 패널(run_all.sh)이 이미 떠 있음 -> 그 터미널에서 Ctrl+C 로 먼저 끄고 다시 실행하세요 (CARLA·Autoware 는 켜 둬도 됨)"; exit 1
fi
if pgrep -f CarlaUE4-Linux-Shipping > /dev/null && docker ps --format '{{.Names}}' | grep -qx i1_aw; then
  say "1/4 CARLA·Autoware 이미 켜져 있음 -> 그대로 씀"
else
  if pgrep -f CarlaUE4-Linux-Shipping > /dev/null || docker ps --format '{{.Names}}' | grep -qx i1_aw; then
    say "CARLA/Autoware 가 반만 켜져 있음 -> 끄고 새로 켬"; bash "$DOWN"; sleep 3
  fi
  say "1/4 CARLA + Autoware 켜는 중 (로그 $LOG/frozen_$T.log)"
  WORLD=${WORLD:-1} RVIZ=${RVIZ:-1} bash "$V5/frozen_up.sh" > $LOG/frozen_$T.log 2>&1 &
  FU=$!
  for i in $(seq 1 $(( ${READY_MIN:-20} * 12 ))); do
    grep -q "준비 끝" $LOG/frozen_$T.log && break
    kill -0 $FU 2>/dev/null || { say "frozen_up.sh 가 중간에 끝남:"; tail -20 $LOG/frozen_$T.log; cleanup; exit 1; }
    sleep 5
  done
  grep -q "준비 끝" $LOG/frozen_$T.log || { say "Autoware 가 ${READY_MIN:-20}분 안에 안 뜸:"; tail -20 $LOG/frozen_$T.log; cleanup; exit 1; }
fi

say "2/4 판단(반대 방향) + 안전 감시 켜는 중 (로그 $LOG/run_all_$T.log)"
SHUTTLE_DIRECTION=reverse bash "$V5/run_all.sh" < /dev/null > $LOG/run_all_$T.log 2>&1 &
RA=$!
for i in $(seq 1 60); do curl -s -o /dev/null localhost:8765/api/state && break; sleep 2; done
curl -s -o /dev/null localhost:8765/api/state || { say "패널이 안 뜸:"; tail -20 $LOG/run_all_$T.log; cleanup; exit 1; }
curl -s localhost:8765/api/state | grep -q reverse || { say "반대 방향으로 안 떴음 (노선 이름에 reverse 없음):"; tail -20 $LOG/run_all_$T.log; cleanup; exit 1; }
if [ -n "$DISPLAY" ] && command -v xdg-open > /dev/null; then     # 버튼 패널 창 열기 (녹화에 같이 나오게)
  say "버튼 패널 창 여는 중 (http://localhost:8765)"
  xdg-open http://localhost:8765 > /dev/null 2>&1 &
else
  say "화면이 없어 패널 창은 안 엶 (직접 열기: http://localhost:8765)"
fi
sleep 15    # 측위·경로 준비 + 창 뜨는 여유

say "3/4 반대 방향 한 바퀴 (약 4 km, 20~30분)"
ARGS="--keep"     # 끄기는 이 스크립트가 함
[ "${NO_RECORD:-0}" = 1 ] && ARGS="$ARGS --no-record"
cd ~ && $PY "$V5/tools/reverse_lap.py" $ARGS

say "4/4 정리"
cleanup
say "끝. 결과: $(ls -dt ~/reverse_lap_* | head -1)"
