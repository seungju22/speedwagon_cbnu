#!/bin/bash
# 세션98 1e: s93b_alive_watch.sh 사본 + (1) 그때 단계(기동 중 / 주행 중 구간 이름)를 <단계 파일>에서 읽어 적음 (2) 죽은 컨테이너 이름(__node:=)
#   (3) Autoware 도커 컨테이너(i1_aw) 자체가 내려간 것도 죽음으로 봄 (4) 모든 세션 공용 표 integration/logs/container_deaths_s98.csv 에 한 줄 더함
# 런치 로그에 'process has died' 줄이 나오면 <fail 파일>에 시각·단계·죽은 프로세스·종료 코드·직전 로그 8줄·자원을 쓰고 끝남(다시 띄우지 않음)
# 회차 스크립트(s98_run_loop_scn.sh)가 fail 파일을 보고 지금 구간을 끊고 남은 구간을 안 돌고 평소 순서로 내림. 그 회차는 '도구 실패'
# 사용: s98_alive_watch.sh <i5_launch 로그> <fail 파일> <단계 파일> <회차 이름>   (부르는 쪽이 PID 로 끔)
L=$1; F=$2; P=$3; TAG=$4; CSV=${DEATHCSV:-~/campus_mobility_sim/integration/logs/container_deaths_s98.csv}
[ -f $CSV ] || echo "wall,tag,phase,node,exit_code,avail_MiB,swap_used_MiB" > $CSV
while true; do
  n=""; [ -f "$L" ] && n=$(grep -n -m1 'process has died' "$L" | cut -d: -f1)
  gone=0; [ -z "$n" ] && [ -f "$P" ] && ! grep -q '^기동 전' "$P" && [ "$(docker inspect -f '{{.State.Running}}' i1_aw 2>/dev/null)" != true ] && gone=1
  if [ -n "$n" ] || [ $gone = 1 ]; then
    ph=$(cat "$P" 2>/dev/null); av=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo); sw=$(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{print int((t-f)/1024)}' /proc/meminfo)
    if [ -n "$n" ]; then line=$(sed -n ${n}p "$L"); node=$(echo "$line" | grep -o '__node:=[A-Za-z_]*' | head -1 | cut -d= -f2); code=$(echo "$line" | grep -o 'exit code [-0-9]*' | grep -o '[-0-9]*$')
    else line="i1_aw 컨테이너 내려감"; node=i1_aw; code=$(docker inspect -f '{{.State.ExitCode}}' i1_aw 2>/dev/null); fi
    {
      echo "time $(date +%T)"
      echo "phase ${ph:-모름}"
      echo "died $(echo "$line" | cut -c1-200)"
      echo "node ${node:-모름} exit_code ${code:-모름}"
      if [ -n "$n" ]; then echo "--- 직전 로그 8줄"; sed -n "$((n>8 ? n-8 : 1)),$((n-1))p" "$L" | cut -c1-220; fi
      echo "--- 자원"
      echo "avail_MiB $av swap_used_MiB $sw loadavg $(cut -d' ' -f1-3 /proc/loadavg)"
      echo "container $(docker stats --no-stream --format '{{.Name}} {{.CPUPerc}} {{.MemUsage}}' i1_aw 2>/dev/null)"
    } > "$F"
    echo "$(date '+%F %T'),$TAG,${ph:-모름},${node:-모름},${code:-모름},$av,$sw" >> $CSV
    exit 0
  fi
  sleep 2
done
