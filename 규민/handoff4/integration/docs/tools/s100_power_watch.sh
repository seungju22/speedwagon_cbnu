#!/bin/bash
# 세션100: 전원 감시. N 초마다 AC 연결·배터리 %·상태·전원 프로필을 csv 로 적음(읽기만, 설정 안 바꿈)
#   AC 가 0 이면(시작 때 0 이거나 1 -> 0) 경고 줄을 LOG 와 WARN 파일에 남김. 프로필이 power-saver 로 바뀌어도 경고
#   (99c: 부팅 때부터 AC 0 이었고, 배터리 20% 에서 GNOME 이 power-saver 로 바꿔 배율 0.97 -> 0.6)
# 사용: s100_power_watch.sh <csv> <LOG> <WARN> [초, 기본 5]   끌 때는 띄운 PID 로 kill
CSV=$1; LOG=$2; WARN=$3; N=${4:-5}
AC=${PW_AC_DIR:-$(ls -d /sys/class/power_supply/A* 2>/dev/null | head -1)}; BAT=${PW_BAT_DIR:-$(ls -d /sys/class/power_supply/BAT* 2>/dev/null | head -1)}   # PW_*_DIR 은 시험용
[ -s "$CSV" ] || echo "time,epoch,ac,bat_pct,bat_status,profile" > "$CSV"
pac=""; ppr=""
while true; do
  ac=$(cat $AC/online 2>/dev/null || echo -); pc=$(cat $BAT/capacity 2>/dev/null || echo -); st=$(cat $BAT/status 2>/dev/null || echo -)
  pr=$(timeout 3 powerprofilesctl get 2>/dev/null || echo -)
  echo "$(date +%T),$(date +%s),$ac,$pc,$st,$pr" >> "$CSV"
  if [ "$ac" = 0 ] && [ "$pac" != 0 ]; then m="$(date +%T) 경고 AC 전원 빠짐(ac 0, 배터리 $pc% $st, 프로필 $pr). 이 뒤 구간은 배터리로 표시"; echo "$m" >> "$LOG"; echo "$m" >> "$WARN"; fi
  if [ "$ac" = 1 ] && [ "$pac" = 0 ]; then m="$(date +%T) AC 전원 다시 연결(배터리 $pc%, 프로필 $pr)"; echo "$m" >> "$LOG"; echo "$m" >> "$WARN"; fi
  if [ "$pr" = power-saver ] && [ "$ppr" != power-saver ]; then m="$(date +%T) 경고 전원 프로필 power-saver(배터리 $pc%)"; echo "$m" >> "$LOG"; echo "$m" >> "$WARN"; fi
  pac=$ac; ppr=$pr; sleep $N
done
