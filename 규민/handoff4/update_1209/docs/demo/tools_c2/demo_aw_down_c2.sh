#!/bin/bash
# 세션107 c2: docs/demo/tools_c/demo_aw_down_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: docs/demo/tools_b/demo_aw_down.sh 사본(도구 자리 tools_c, 기록 $L). 순서 그대로:
#   컨테이너가 남아 있으면(비정상) 기록한 브리지 PID 에 SIGINT -> 최대 BR_WAIT(60) s -> docker stop -t 60 i1_aw. 그다음 i5_cleanup.py(동기 끄기), 10 s 뒤 CARLA 생존 확인(죽었으면 9)
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh; TAG=$1
log() { echo "$(date +%T) aw_down $*" >> $O/demo.log; }
carla_up() { source $S/pids.env 2>/dev/null; kill -0 "$CARLA" 2>/dev/null; }
if docker ps --format '{{.Names}}' | grep -q '^i1_aw$'; then
  BR=$(cat $L/bridge_$TAG.pid 2>/dev/null)
  if [ -z "$BR" ]; then BRS=$(docker exec i1_aw pgrep -f "[a]utoware_carla_interface/lib/autoware_carla_interface/autoware_carla_interface"); [ "$(echo "$BRS" | grep -c .)" = 1 ] && BR=$BRS; fi
  log "컨테이너 남음(비정상), bridge pid [${BR:-못 찾음}] SIGINT"
  if [ -n "$BR" ] && docker exec i1_aw kill -INT $BR 2>/dev/null; then
    for i in $(seq 1 ${BR_WAIT:-60}); do docker exec i1_aw kill -0 $BR 2>/dev/null || break; sleep 1; done; log "bridge 끝 기다림 ${i}s"
  fi
  t0=$(date +%s); docker stop -t 60 i1_aw >> $O/demo.log 2>&1; log "docker stop $(( $(date +%s)-t0 ))s"
fi
r=$($PY $T/i5_cleanup.py 2>>$O/demo.log | tail -1); log "i5_cleanup: $r"
sleep 10; carla_up || { log "CARLA 죽음"; exit 9; }
log "CARLA 살아 있음(PID $CARLA)"; exit 0
