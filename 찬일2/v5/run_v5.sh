#!/bin/bash
# 셔틀 v5 실행. 먼저 다른 터미널에서 Autoware 를 띄운 뒤 실행
#   CARLA (동결 판, 스프린터):   bash ~/speedwagon_cbnu/찬일2/v5/frozen_up.sh  (준비 끝이 나올 때까지)
#   판단 + 성주 안전 감시를 같이: bash run_all.sh
#   플래닝 시뮬레이터:   Autoware 컨테이너를 띄운 뒤 SHUTTLE_CARLA_DRAW=0 CT=<컨테이너> bash run_v5.sh
#
#   bash run_v5.sh                              -> 컨테이너(i1_aw) 안에서 노드 실행, 동결 판 스프린터 노선 (Autoware 는 frozen_up.sh 로)
#   SHUTTLE_MAP=v33d bash run_v5.sh             -> 옛 판 v3.3d 노선 (SHUTTLE_VEHICLE=prius 도 이때만)
#   MODE=host bash run_v5.sh                    -> 호스트 ROS 에서 실행
#   그 밖의 설정은 README.md "환경 변수"
D=$(cd "$(dirname "$0")" && pwd)
CT=${CT:-i1_aw}
PORT=${SHUTTLE_UI_PORT:-8765}
export SHUTTLE_DIRECT_LEGS=${SHUTTLE_DIRECT_LEGS-all}   # [sungju 12/15k]
PASS="SHUTTLE_INITIAL_KEY SHUTTLE_DIRECT_LEGS SHUTTLE_UI_HOST SHUTTLE_UI_PORT SHUTTLE_CARLA_DRAW SHUTTLE_VEHICLE SHUTTLE_ROUTE SHUTTLE_OPERATION SHUTTLE_IDLE_MODE
      SHUTTLE_IDLE_HOME SHUTTLE_DWELL_SEC SHUTTLE_WATCHDOG SHUTTLE_UTURN_GATE SHUTTLE_STUCK_SEC SHUTTLE_STUCK_ALERT_SEC
      SHUTTLE_UTURN_APPROACH_M SHUTTLE_UTURN_CHECK_R SHUTTLE_UTURN_CLEAR_SEC SHUTTLE_OBJECTS_TOPIC SHUTTLE_LOG_DIR
      SHUTTLE_NO_DEST_POLICY SHUTTLE_EST_SPEED SHUTTLE_DIRECTION SHUTTLE_HOLD_VIA SHUTTLE_SAFETY_TOPIC SHUTTLE_MAP
      SHUTTLE_TRAJ_TOPICS SHUTTLE_NEAR_GOAL_M SHUTTLE_NEAR_GOAL_SEC SHUTTLE_PLANNER_DEAD_SEC SHUTTLE_ROUTE_CHANGE_MIN_SEC"
ENVS="SHUTTLE_UI_PORT=$PORT"
for v in $PASS; do [ -n "${!v}" ] && ENVS="$ENVS $v=${!v}"; done

(sleep 5; xdg-open "http://localhost:$PORT" > /dev/null 2>&1) &

if [ "$MODE" = host ]; then
  source ~/autoware/install/setup.bash
  cd "$D" && PYTHONPATH=$HOME/campus_mobility_sim/.venv-carla/lib/python3.10/site-packages:$PYTHONPATH \
    exec env $ENVS python3 -u shuttle_v5.py
fi

docker ps --format '{{.Names}}' | grep -qx "$CT" || { echo "$CT 컨테이너가 없습니다. 먼저 Autoware 를 띄우세요."; exit 1; }
if [ "$SKIP_COPY" != 1 ]; then      # run_all.sh 가 이미 넣었으면 건너뜀 (안전 감시가 같은 폴더를 쓰는 중)
  docker exec "$CT" rm -rf /tmp/shuttle_v5
  docker exec "$CT" mkdir -p /tmp/shuttle_v5
  docker cp "$D/." "$CT:/tmp/shuttle_v5/" > /dev/null
  docker exec "$CT" chmod -R a+rwX /tmp/shuttle_v5
fi
echo "버튼 패널: http://localhost:$PORT  (Ctrl+C 로 셔틀 노드 끔, 기록은 컨테이너 /tmp/shuttle 에 남음)"
TTY=-it; [ -t 0 ] || TTY=-i      # 터미널 없이(자동 실행·nohup) 띄울 때는 -t 를 빼야 함
exec docker exec $TTY -u 1000:1000 "$CT" bash -c "source /opt/autoware/setup.bash; cd /tmp/shuttle_v5; $ENVS python3 -u shuttle_v5.py"
