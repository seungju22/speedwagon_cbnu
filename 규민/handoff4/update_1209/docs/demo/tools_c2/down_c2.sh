#!/bin/bash
# 세션107 c2: docs/demo/tools_c/down_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: logs/s105b/carla/down.sh 사본(도구 자리 tools_c). 바꾼 것: 보호 해시 대신 동결 해시 둘을 끝에 봄
# pids.env 의 PID 로만: 컨테이너 남았으면 docker stop -> 감시 -> CARLA(SIGINT, 20 s 뒤 KILL) -> inhibit
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh; source $S/pids.env; cd $C
log() { echo "$(date +%T) $*" >> $S/server.log; }
docker ps --format '{{.Names}}' | grep -q i1_aw && { docker stop -t 20 i1_aw >> $S/server.log 2>&1; log "container stopped"; }
kill $MON 2>/dev/null; sleep 1; kill -INT $CARLA 2>/dev/null; for i in $(seq 1 20); do kill -0 $CARLA 2>/dev/null || break; sleep 1; done; kill -0 $CARLA 2>/dev/null && kill -KILL $CARLA
kill $INH 2>/dev/null; docker ps --format '{{.Names}}' > $S/docker_after.txt
(sha256sum -c map/maps/frozen_1127.sha256; sha256sum -c map/maps/frozen_v31.sha256) > $S/frozen_after.txt 2>&1; log "frozen after $(grep -c ': OK' $S/frozen_after.txt)/43 OK"
touch $S/DOWN_DONE; log "down: carla $(ps -eo comm | grep -c '^CarlaUE4-Linux') containers $(wc -l < $S/docker_after.txt) avail $(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)MiB"
