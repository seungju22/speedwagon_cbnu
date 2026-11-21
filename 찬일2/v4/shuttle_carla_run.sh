#!/bin/bash
# 셔틀 loop8 (CARLA) 실행. 먼저 다른 터미널에서 ~/campus_mobility_sim/shuttle_carla_up.sh 로 Autoware 를 띄운 뒤 실행
#   bash shuttle_carla_run.sh            -> 컨테이너(i1_aw) 안에서 노드 실행 (Autoware 1.9.0 과 같은 ROS 환경)
#   MODE=host bash shuttle_carla_run.sh  -> 호스트에서 실행 (호스트 ROS 2 가 컨테이너와 같은 배포판일 때)
# 버튼 패널: 브라우저에서 http://localhost:8765 (컨테이너가 host 네트워크라 호스트 브라우저에서 바로 열림)
#   휴대폰으로 누르려면 SHUTTLE_UI_HOST=0.0.0.0 bash shuttle_carla_run.sh 후 http://<노트북 IP>:8765
D=$(cd "$(dirname "$0")" && pwd)
CT=${CT:-i1_aw}
PORT=${SHUTTLE_UI_PORT:-8765}
ENVS="SHUTTLE_UI_HOST=${SHUTTLE_UI_HOST:-127.0.0.1} SHUTTLE_UI_PORT=$PORT SHUTTLE_CARLA_DRAW=${SHUTTLE_CARLA_DRAW:-1}"

(sleep 5; xdg-open "http://localhost:$PORT" > /dev/null 2>&1) &

if [ "$MODE" = host ]; then
  source ~/autoware/install/setup.bash
  export SHUTTLE_UI_HOST=${SHUTTLE_UI_HOST:-127.0.0.1} SHUTTLE_UI_PORT=$PORT
  PYTHONPATH=$HOME/campus_mobility_sim/.venv-carla/lib/python3.10/site-packages:$PYTHONPATH \
    exec python3 -u "$D/shuttle_v2_loop8_carla.py"
fi

docker ps --format '{{.Names}}' | grep -qx "$CT" || { echo "$CT 컨테이너가 없습니다. 먼저 shuttle_carla_up.sh 를 실행하세요."; exit 1; }
docker exec "$CT" mkdir -p /tmp/shuttle
docker cp "$D/shuttle_v2_loop8_carla.py" "$CT:/tmp/shuttle/" > /dev/null
docker cp "$D/shuttle_panel.html" "$CT:/tmp/shuttle/" > /dev/null
docker exec "$CT" chmod -R a+r /tmp/shuttle
echo "버튼 패널: http://localhost:$PORT  (Ctrl+C 로 셔틀 노드 끔)"
exec docker exec -it -u 1000:1000 "$CT" bash -c "source /opt/autoware/setup.bash; $ENVS python3 -u /tmp/shuttle/shuttle_v2_loop8_carla.py"
