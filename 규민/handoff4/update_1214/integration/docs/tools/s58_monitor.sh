#!/bin/bash
# I4 자원 감시(서버 자율 운용 규칙 3): 5초마다 avail/swap/CPU/CARLA RSS,
# 15초마다 컨테이너 docker stats. 가용 1GiB 미만 30초 또는 swap 7GiB 초과면
# Autoware 컨테이너 -> CARLA 순서로 내리고 끝낸다.
# 10/13 사본: CARLA 를 pkill -f 대신 기록한 PID 로 끈다(세 번째 인자)
# 사용: s58_monitor.sh <log> [container] <carla_pid>
LOG=$1; CT=${2:-i1_aw}; CPID=$3; low=0; k=0
read -r _ u n s i _ < /proc/stat; pt=$((u+n+s+i)); pi=$i
echo "time avail_MiB swap_used_MiB cpu_pct carla_rss_MiB [ct_cpu ct_mem]" >> $LOG
while true; do
  sleep 5; k=$((k+1))
  read -r _ u n s i _ < /proc/stat; t=$((u+n+s+i)); cpu=$(( 100*((t-pt)-(i-pi))/(t-pt) )); pt=$t; pi=$i
  av=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo)
  sw=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{print int((t-f)/1024)}' /proc/meminfo)
  cr=$(ps -C CarlaUE4-Linux-Shipping -o rss= 2>/dev/null | awk '{s+=$1}END{print int(s/1024)}')
  ds=""; [ $((k%3)) -eq 0 ] && ds=$(docker stats --no-stream --format '{{.CPUPerc}} {{.MemUsage}}' $CT 2>/dev/null | awk '{print $1, $2}')
  echo "$(date +%T) $av $sw $cpu $cr $ds" >> $LOG
  if [ $av -lt 1024 ]; then low=$((low+5)); else low=0; fi
  if [ $low -ge 30 ] || [ $sw -gt 7168 ]; then
    echo "$(date +%T) STOP avail=$av swap=$sw low_s=$low" >> $LOG
    docker stop -t 20 $CT >> $LOG 2>&1
    kill -INT $CPID ; sleep 10; kill -KILL $CPID 2>/dev/null
    echo "$(date +%T) STOPPED" >> $LOG; exit 1
  fi
done
