#!/bin/bash
# 판단(찬일2/v5) + 제어(성주 안전 감시 통합판 control/safety_supervisor.py) + 버튼 패널을 한 번에 띄움
# 먼저 다른 터미널에서 bash ~/speedwagon_cbnu/찬일2/v5/frozen_up.sh  ("준비 끝" 까지)
#
#   bash run_all.sh                 -> 둘 다 컨테이너(i1_aw) 안에서. 안전 감시 기록은 컨테이너 ~/sv_logs, 판단 기록은 /tmp/shuttle
#   SV=0 bash run_all.sh            -> 판단만 (= run_v5.sh). 성주 원본 v2 를 따로 띄워도 판단이 /safety_supervisor/status 를 읽음
#   SV_ENABLE=off bash run_all.sh   -> 안전 감시 판단·기록만 하고 물체 때문에 세우지는 않음 (운행 속도 정책·판단 정지 요청은 그대로)
# 성주 shuttle_node 는 띄우지 않음: 호출·경로는 판단이, 속도 정책(15/10/8/2 km/h)은 안전 감시 통합판이 함 (INTERFACE.md)
D=$(cd "$(dirname "$0")" && pwd)
CT=${CT:-i1_aw}
S='source /opt/autoware/setup.bash;'
docker ps --format '{{.Names}}' | grep -qx "$CT" || { echo "$CT 컨테이너가 없습니다. 먼저 frozen_up.sh 로 Autoware 를 띄우세요."; exit 1; }
if [ "${SV:-1}" = 1 ]; then
  docker exec "$CT" rm -rf /tmp/shuttle_v5 && docker exec "$CT" mkdir -p /tmp/shuttle_v5
  docker cp "$D/." "$CT:/tmp/shuttle_v5/" > /dev/null && docker exec "$CT" chmod -R a+rwX /tmp/shuttle_v5
  docker exec "$CT" pkill -f '[s]afety_supervisor.py' 2>/dev/null
  docker exec -u 1000:1000 -d "$CT" bash -c "$S cd /tmp/shuttle_v5; SHUTTLE_MAP=${SHUTTLE_MAP:-v33zb} python3 -u control/safety_supervisor.py > /tmp/safety_supervisor.log 2>&1"
  sleep 3
  [ "${SV_ENABLE:-on}" = off ] && docker exec -u 1000:1000 "$CT" bash -c "$S ros2 topic pub -1 /safety_supervisor/cmd std_msgs/msg/String '{data: enable off}'" > /dev/null
  echo "안전 감시(통합판) 켬. 상태: docker exec -u 1000:1000 $CT bash -c '$S ros2 topic echo /safety_supervisor/status'"
  echo "  로그: docker exec $CT tail -f /tmp/safety_supervisor.log"
  trap "docker exec $CT pkill -INT -f '[s]afety_supervisor.py'" EXIT
fi
SKIP_COPY=${SV:-1} bash "$D/run_v5.sh"
