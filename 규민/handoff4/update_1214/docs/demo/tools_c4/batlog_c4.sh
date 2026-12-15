#!/bin/bash
# 12/14 c4: 전원 기록. 10 s 마다 시각·배터리 %·전력 W·충전 상태·AC·가용 메모리·CPU 온도(k10temp)·전원 모드를 CSV 한 줄. 읽기만 함
# 사용: batlog_c4.sh <출력 csv> [간격 s]. 끝내기는 띄울 때 적은 PID 로(kill). 출력 파일이 있으면 이어 씀
O=$1; I=${2:-10}; B=/sys/class/power_supply/BAT0
HW=""; for h in /sys/class/hwmon/hwmon*; do [ "$(cat $h/name 2>/dev/null)" = k10temp ] && HW=$h/temp1_input; done
[ -f "$O" ] || echo "time,bat_pct,power_W,status,ac,avail_MiB,cpu_C,profile" > "$O"
while true; do
  pw=$(cat $B/power_now 2>/dev/null); t=$( [ -n "$HW" ] && awk '{printf "%.1f", $1/1000}' $HW )
  echo "$(date +%T),$(cat $B/capacity),$(awk -v p=${pw:-0} 'BEGIN{printf "%.2f", p/1e6}'),$(cat $B/status),$(cat /sys/class/power_supply/ADP1/online),$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo),${t:-},$(timeout 3 powerprofilesctl get 2>/dev/null)" >> "$O"
  sleep $I
done
