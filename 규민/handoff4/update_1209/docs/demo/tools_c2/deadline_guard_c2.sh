#!/bin/bash
# 세션107 c2: docs/demo/tools_c/deadline_guard_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: logs/s105b/carla/deadline_guard.sh 사본(도구 자리 tools_c). deadline.txt 시각이 지나면 down_c.sh 뒤 DEADLINE_STOP
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh
while true; do
  [ -f $S/DOWN_DONE ] && exit 0
  dl=$(cat $S/deadline.txt 2>/dev/null || echo 0)
  if [ $(date +%s) -gt $dl ]; then echo "$(date +%T) DEADLINE $(date -d @$dl +%T) 지남 -> down_c2.sh" >> $S/server.log; bash $D/down_c2.sh; echo DEADLINE > $S/DEADLINE_STOP; exit 0; fi
  sleep 30
done
