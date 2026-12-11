#!/bin/bash
# 세션107 c2: docs/demo/tools_c/memguard_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: logs/s105b/carla/memguard.sh 사본(도구 자리 tools_c). 규칙 3: 가용 1 GiB 밑 30 s 또는 swap 7 GiB 넘으면 down_c.sh 뒤 MEMSTOP
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh; low=0
while true; do
  av=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo); sw=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{print int((t-f)/1024)}' /proc/meminfo)
  if [ $av -lt 1024 ]; then low=$((low+5)); else low=0; fi
  if [ $low -ge 30 ] || [ $sw -gt 7168 ]; then echo "$(date +%T) STOP avail $av swap $sw low ${low}s -> down_c2.sh" >> $S/memguard.log; bash $D/down_c2.sh; echo MEMSTOP > $S/MEMSTOP; exit 0; fi
  sleep 5
done
