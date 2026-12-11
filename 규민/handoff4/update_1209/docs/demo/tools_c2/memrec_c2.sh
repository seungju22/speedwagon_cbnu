#!/bin/bash
# 세션107 c2: docs/demo/tools_c/memrec_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: logs/s105b/death/memrec.sh 사본(도구 자리 tools_c, 출력 $L/memrec.csv). 5 s 마다 가용·swap·컨테이너·단계. DOWN_DONE 이면 끝
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh; M=$L/memrec.csv
[ -f $M ] || echo "time,avail_MiB,swap_MiB,docker_mem,docker_cpu,phase,node_rss_MiB,ac" > $M   # c2: 끝 칸 ac(전원 감시). 지난 칸 자리는 그대로
while [ ! -f $S/DOWN_DONE ]; do
  t=$(date +%T); av=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo); sw=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{print int((t-f)/1024)}' /proc/meminfo)
  ds=$(timeout 4 docker stats --no-stream --format '{{.MemUsage}};{{.CPUPerc}}' i1_aw 2>/dev/null | head -1); dm=${ds%%;*}; dc=${ds##*;}
  ph=$(ls -t $L/phase_*.txt 2>/dev/null | head -1); p=$( [ -n "$ph" ] && tail -1 "$ph" | tr ',' ' ' | cut -c1-70)
  nr=$(ps -eo rss=,args= | awk '{for(i=2;i<=NF;i++) if($i ~ /^__node:=/){n=substr($i,9); s[n]+=$1}} END{for(n in s) printf "%s=%d ", n, s[n]/1024}')
  ac=$(cat /sys/class/power_supply/ADP1/online 2>/dev/null); [ "$ac" = 1 ] || echo "$t AC ${ac:-?} 경고(규칙 8: 회차 도중이면 기록만)" >> $S/power.log
  echo "$t,$av,$sw,${dm:-none},${dc:-none},${p:-none},${nr:-none},${ac:-?}" >> $M
  sleep 5
done
