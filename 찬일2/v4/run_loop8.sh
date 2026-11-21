#!/bin/bash
# 셔틀 loop8 실행 (터미널 B). Autoware 컨테이너(ps_loop)가 먼저 떠 있어야 한다 -> 찬일2/README.md "v4 실행 방법" 1번
# 하는 일: 초기 위치를 정문에 놓기 -> 버튼 창 라이브러리 설치 -> loop8 복사 -> 실행
# 사용: bash 찬일2/v4/run_loop8.sh [--no-gui]
#   CT=<컨테이너 이름>  (기본 ps_loop, CARLA 연동이면 i1_aw)
#   NO_INIT=1           초기 위치를 이미 잡았으면 건너뜀
CT=${CT:-ps_loop}
DIR="$(cd "$(dirname "$0")" && pwd)"
S='source /opt/autoware/setup.bash;'

if ! docker ps --format '{{.Names}}' | grep -qx "$CT"; then
  echo "컨테이너 $CT 가 떠 있지 않습니다. 먼저 Autoware 를 실행하세요 (README v4 실행 방법 1번)."
  exit 1
fi

echo "[1/4] Autoware 준비 기다리는 중..."
for i in $(seq 1 60); do
  docker exec -u 1000:1000 $CT bash -c "$S ros2 service list 2>/dev/null" | grep -q /api/localization/initialize && break
  sleep 3
done

if [ "$NO_INIT" != 1 ]; then
  echo "[2/4] 초기 위치: 정문(1번) 정류장"
  docker exec -u 1000:1000 $CT bash -c "$S ros2 service call /api/localization/initialize autoware_adapi_v1_msgs/srv/InitializeLocalization \
\"{pose: [{header: {frame_id: map}, pose: {pose: {position: {x: 379.257, y: 886.011, z: 0.0}, orientation: {z: 0.951546, w: 0.307506}}, \
covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0.01,0,0,0, 0,0,0,0.01,0,0, 0,0,0,0,0.01,0, 0,0,0,0,0,0.07]}}]}\"" > /dev/null
  sleep 3
fi

if [ "$1" != "--no-gui" ]; then
  echo "[3/4] 버튼 창 라이브러리 (python3-tk, fonts-nanum)"
  docker exec $CT bash -c "python3 -c 'import tkinter' 2>/dev/null" || \
    docker exec -u 0 $CT bash -c "apt-get update -qq && apt-get install -y -qq python3-tk fonts-nanum > /dev/null" || \
    echo "  설치 실패 -> --no-gui 로 실행하세요"
  xhost +local: > /dev/null 2>&1
fi

echo "[4/4] loop8 실행"
docker cp "$DIR/shuttle_v2_loop8.py" $CT:/tmp/shuttle_v2_loop8.py
docker exec -it -u 1000:1000 $CT bash -c "$S python3 /tmp/shuttle_v2_loop8.py $1"
