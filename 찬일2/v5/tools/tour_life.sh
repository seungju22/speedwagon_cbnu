#!/bin/bash
# 시연용 꾸밈 판 + 교내 생활을 한 번에 (12/16)
#   규민 발표 꾸밈 판 v5.1f (frozen_up.sh WORLD=1 TOUR=1: 사진 외벽·정문·꾸밈 957개)
#   + 판단·성주 안전 감시·패널 (run_all.sh)
#   + 성주 교내 차량·학생 (tools/sj/campus_life.py) + 건물 이름표 (tools/sj/campus_labels.py)
#
#   nohup bash ~/speedwagon_cbnu/찬일2/v5/tools/tour_life.sh > ~/tour_life.log 2>&1 &
#   tail -f ~/tour_life.log          # "교내 생활 켬"이 나오면 패널 http://localhost:8765 에서 호출
#   끄기: pkill -f tools/tour_life.sh  (TERM. 이 터미널에서 띄웠으면 Ctrl+C) -> 차·학생 지우고 CARLA·Autoware 까지 끔
#   (nohup ... & 로 띄운 스크립트는 INT 를 무시함 -> 끌 때는 TERM)
#
# 고를 것 (환경 변수)
#   TOUR=1 (기본) | 16           꾸밈 판 외벽 고르기 (frozen_up.sh 와 같음)
#   CARS=6 WALKERS=20            교내 차·학생 수 (노트북이 버거우면 CARS=4 WALKERS=12, 성주 시험값)
#   CROSS=0.05                   길을 건너는 학생 비율 (0~1). 학생은 인도에서 생기고 인도 목적지로만 감(차도는 건널 때만)
#   HONK=8                       셔틀 앞 차도에 이 초보다 오래 있는 학생은 경적처럼 인도로 보냄 (tools/horn.py, 0 이면 끔)
#   RADIUS=150                   셔틀 둘레 몇 m 안에서만 돌아다니게 할지
#   LABELS=1                     건물 번호 이름표 (0 이면 안 띄움, CODES=1 이면 번호만)
#   PERCEPTION=gt|clustering     frozen_up.sh 로 그대로 넘김 (기본 gt: 차·학생도 정답 객체로 잡힘)
#   RVIZ=1  KEEP=0 (1 이면 끝나도 CARLA·Autoware 안 끔)  READY_MIN=25
V5=$(cd "$(dirname "$0")/.." && pwd)
DOWN="$V5/../v4/demo_down.sh"
PY=~/campus_mobility_sim/.venv-carla/bin/python
LOG=~/tour_life_logs; mkdir -p $LOG
T=$(date +%m%d_%H%M%S)
say(){ echo "[$(date +%H:%M:%S)] $*"; }
cleanup(){
  [ -n "$LIFE" ] && kill -INT $LIFE 2>/dev/null && for i in $(seq 1 15); do kill -0 $LIFE 2>/dev/null || break; sleep 1; done
  [ -n "$LAB" ] && kill -INT $LAB 2>/dev/null
  [ -n "$RA" ] && kill -TERM $RA 2>/dev/null && sleep 3   # 백그라운드 bash 는 INT 를 무시
  if [ "${KEEP:-0}" != 1 ]; then say "CARLA·Autoware 끄는 중"; bash "$DOWN"; fi
  [ -n "$FU" ] && kill $FU 2>/dev/null
}
trap 'say "끄는 중"; cleanup; exit 0' INT TERM

if pgrep -f CarlaUE4-Linux-Shipping > /dev/null || docker ps --format '{{.Names}}' | grep -qx i1_aw; then
  say "이미 CARLA/Autoware 가 켜져 있음 -> 먼저 끄고 꾸밈 판으로 새로 켬"; bash "$DOWN"; sleep 3
fi

say "1/3 CARLA + 꾸밈 판(TOUR=${TOUR:-1}) + Autoware 켜는 중 (오래 걸림, 로그 $LOG/frozen_$T.log)"
WORLD=1 TOUR=${TOUR:-1} RVIZ=${RVIZ:-1} bash "$V5/frozen_up.sh" > $LOG/frozen_$T.log 2>&1 &
FU=$!
for i in $(seq 1 $(( ${READY_MIN:-25} * 12 ))); do
  grep -q "준비 끝" $LOG/frozen_$T.log && break
  kill -0 $FU 2>/dev/null || { say "frozen_up.sh 가 중간에 끝남:"; tail -20 $LOG/frozen_$T.log; cleanup; exit 1; }
  sleep 5
done
grep -q "준비 끝" $LOG/frozen_$T.log || { say "Autoware 가 ${READY_MIN:-25}분 안에 안 뜸:"; tail -20 $LOG/frozen_$T.log; cleanup; exit 1; }

say "2/3 판단 + 안전 감시 + 패널 켜는 중 (로그 $LOG/run_all_$T.log)"
bash "$V5/run_all.sh" < /dev/null > $LOG/run_all_$T.log 2>&1 &
RA=$!
for i in $(seq 1 60); do curl -s -o /dev/null localhost:8765/api/state && break; sleep 2; done
curl -s -o /dev/null localhost:8765/api/state || { say "패널이 안 뜸:"; tail -20 $LOG/run_all_$T.log; cleanup; exit 1; }

say "3/3 셔틀(ego_vehicle)이 CARLA 에 생기길 기다림"   # 패널은 브리지가 셔틀을 소환하기 전에 뜸 -> 바로 띄우면 campus_life 가 ego 없음으로 끝남
for i in $(seq 1 90); do
  $PY -c "import carla,sys; w=carla.Client('localhost',2000); w.set_timeout(10); w=w.get_world(); w.wait_for_tick(5)
sys.exit(0 if any(v.attributes.get('role_name')=='ego_vehicle' for v in w.get_actors().filter('vehicle.*')) else 1)" 2>/dev/null && break
  sleep 2
done
say "3/3 교내 차 ${CARS:-6}대·학생 ${WALKERS:-20}명 (로그 $LOG/life_$T.log)"
$PY -u "$V5/tools/sj/campus_life.py" --cars ${CARS:-6} --walkers ${WALKERS:-20} \
    --cross ${CROSS:-0.05} --radius ${RADIUS:-150} --offroad --honk ${HONK:-8} > $LOG/life_$T.log 2>&1 &
LIFE=$!
if [ "${LABELS:-1}" = 1 ]; then
  $PY -u "$V5/tools/sj/campus_labels.py" $([ "${CODES:-0}" = 1 ] && echo --codes-only) > $LOG/labels_$T.log 2>&1 &
  LAB=$!
fi
for i in $(seq 1 30); do grep -q "campus life:" $LOG/life_$T.log && break; kill -0 $LIFE 2>/dev/null || break; sleep 2; done
grep "campus life:" $LOG/life_$T.log || { say "교내 생활이 안 뜸:"; tail -10 $LOG/life_$T.log; }

say "교내 생활 켬. 패널 http://localhost:8765 , 장애물 패널은 따로: $PY $V5/tools/carla_scene.py"
say "끄기: pkill -f tools/tour_life.sh"
while kill -0 $FU 2>/dev/null; do sleep 5; done   # frozen_up.sh 가 끝나면(=CARLA·Autoware 죽음) 같이 정리
say "frozen_up.sh 가 끝남 -> 정리"; cleanup
