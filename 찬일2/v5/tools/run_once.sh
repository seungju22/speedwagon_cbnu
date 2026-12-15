#!/bin/bash
# 한 번에: CARLA·Autoware 켜기 -> 판단+안전 감시 -> 자동 시연(녹화) -> 기록 꺼내기 -> CARLA·Autoware 끄기
# 사람이 화면 앞에 없어도 끝까지 가고, 끝나면 다 꺼짐 (Claude Code 원격 실행용)
#
#   nohup bash ~/speedwagon_cbnu/찬일2/v5/tools/run_once.sh > ~/run_once.log 2>&1 &
#   tail -f ~/run_once.log                   # 진행 보기
#   결과: ~/auto_demo_<시각>/result.txt, demo.mp4, summary.md
#
# 고를 것 (환경 변수)
#   SCENES=1,2,4,5 (기본, 자동 시연 장면)   WORLD=1 (기본, 건물·나무 레이어)   KEEP=1 (끝나도 안 끔: 문라이트로 보며 이어서 할 때)
#   NO_RECORD=1 (녹화 안 함)   READY_MIN=20 (Autoware 기다리는 최대 분)
# 멈추기: pkill -INT -f run_once.sh  (또는 이 스크립트 터미널에서 Ctrl+C) -> 끄기까지 함
V5=$(cd "$(dirname "$0")/.." && pwd)
DOWN="$V5/../v4/demo_down.sh"
PY=~/campus_mobility_sim/.venv-carla/bin/python
LOG=~/run_once_logs; mkdir -p $LOG
T=$(date +%m%d_%H%M%S)
say(){ echo "[$(date +%H:%M:%S)] $*"; }
cleanup(){
  [ -n "$RA" ] && kill -INT $RA 2>/dev/null
  if [ "${KEEP:-0}" != 1 ]; then say "CARLA·Autoware 끄는 중"; bash "$DOWN"; fi
  [ -n "$FU" ] && kill $FU 2>/dev/null
}
trap 'say "중간에 멈춤"; cleanup; exit 1' INT TERM

if pgrep -f CarlaUE4-Linux-Shipping > /dev/null || docker ps --format '{{.Names}}' | grep -qx i1_aw; then
  say "이미 CARLA/Autoware 가 켜져 있음 -> 먼저 끄고 새로 켬"; bash "$DOWN"; sleep 3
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

say "2/4 판단 + 안전 감시 켜는 중 (로그 $LOG/run_all_$T.log)"
bash "$V5/run_all.sh" < /dev/null > $LOG/run_all_$T.log 2>&1 &
RA=$!
for i in $(seq 1 60); do curl -s -o /dev/null localhost:8765/api/state && break; sleep 2; done
curl -s -o /dev/null localhost:8765/api/state || { say "패널이 안 뜸:"; tail -20 $LOG/run_all_$T.log; cleanup; exit 1; }
sleep 10    # 측위·경로 준비 여유

say "3/4 자동 시연 (장면 ${SCENES:-1,2,4,5})"
ARGS="--scenes ${SCENES:-1,2,4,5} --keep"     # 끄기는 이 스크립트가 함
[ "${NO_RECORD:-0}" = 1 ] && ARGS="$ARGS --no-record"
cd ~ && $PY "$V5/tools/auto_demo.py" $ARGS

say "4/4 정리"
cleanup
say "끝. 결과: $(ls -dt ~/auto_demo_* | head -1)"
