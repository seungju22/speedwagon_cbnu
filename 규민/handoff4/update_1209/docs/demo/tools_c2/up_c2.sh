#!/bin/bash
# 세션107 c2: docs/demo/tools_c/up_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: logs/s105b/carla/up.sh 사본(도구 자리 tools_c). 바꾼 것: 보호 해시(세션마다 다른 protected.sh) 대신 동결 해시 둘(frozen_1127 33·v3.1 10)을 봄, inhibit 이름 demo_c
# 띄우기 전 가용 10 GiB·디스크 10 GiB(규칙 6) -> 동결 확인 -> CARLA(화면 없이) -> 감시 s58_monitor -> 응답까지. PID 는 $S/pids.env
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh; cd $C
log() { echo "$(date +%T) $*" >> $S/server.log; }
av=$(awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo); dk=$(df -BG --output=avail / | tail -1 | tr -dc 0-9)
log "avail ${av}MiB swap $(awk '/SwapTotal/{t=$2}/SwapFree/{f=$2}END{print int((t-f)/1024)}' /proc/meminfo)MiB disk ${dk}G"
[ $av -lt 10240 ] && { log "STOP avail < 10GiB"; ps aux --sort=-rss | head -12 >> $S/server.log; exit 1; }
[ $dk -lt 10 ] && { log "STOP disk < 10GiB"; exit 1; }
(sha256sum -c map/maps/frozen_1127.sha256; sha256sum -c map/maps/frozen_v31.sha256) > $S/frozen_before.txt 2>&1; log "frozen $(grep -c ': OK' $S/frozen_before.txt)/43 OK"
echo "$(date +%T) avail ${av}MiB CARLA: cd ~/carla/CARLA_0.9.15 && nohup systemd-inhibit --what=sleep:idle --who=demo_c --why=\"CARLA demo_c\" ./CarlaUE4.sh -RenderOffScreen -quality-level=Low > $S/carla_1.log 2>&1 &" >> $S/carla_cmd.txt
cd ~/carla/CARLA_0.9.15 && nohup systemd-inhibit --what=sleep:idle --who=demo_c --why="CARLA demo_c" ./CarlaUE4.sh -RenderOffScreen -quality-level=Low > $S/carla_1.log 2>&1 &
INH=$!; cd $C
for i in $(seq 1 60); do CP=$(ps -eo pid,comm | awk '$2 ~ /^CarlaUE4-Linux/ {print $1}' | head -1); [ -n "$CP" ] && break; sleep 2; done
nohup bash $T/s58_monitor.sh $S/monitor.log i1_aw $CP > /dev/null 2>&1 & MON=$!
echo -e "INH=$INH\nCARLA=$CP\nMON=$MON" > $S/pids.env; log "pids INH $INH CARLA $CP MON $MON"
for i in $(seq 1 60); do $PY -c "import carla;c=carla.Client('localhost',2000);c.set_timeout(5);c.get_server_version()" 2>/dev/null && break; sleep 5; done; log "carla up"
