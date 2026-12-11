#!/bin/bash
# 세션107 c2: docs/demo/tools_c/demo_down_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: docs/demo/tools_b/demo_down_b.sh 사본(도구 자리 tools_c, 기록 $L). 띄울 때 적은 PID 로만 끔. PID 파일은 안 지움
#   준비된 항목은 CANCEL 로 회차 스크립트가 스스로 내리게 함 -> 돌던 항목(busy.env)이 끝나길 기다림 -> down_c.sh -> 감시 셋 -> 화면 막기(자식까지) -> idle-delay 되돌림
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh
log() { echo "$(date +%T) down $*" | tee -a $O/demo.log; }
if [ -f $O/armed.env ]; then source $O/armed.env
  if [ -n "$ITEMPID" ] && kill -0 $ITEMPID 2>/dev/null; then touch $G/CANCEL_$TAG; log "준비된 항목 $TAG 취소, 회차 스크립트가 내림 기다림"
    for i in $(seq 1 150); do kill -0 $ITEMPID 2>/dev/null || break; sleep 1; done; log "항목 PID $ITEMPID 끝 기다림 ${i}s"; fi; fi
if [ -f $O/busy.env ]; then source $O/busy.env; if [ -n "$BUSY" ] && kill -0 $BUSY 2>/dev/null; then log "내리는 중인 항목 PID $BUSY 기다림"
    for i in $(seq 1 150); do kill -0 $BUSY 2>/dev/null || break; sleep 1; done; log "항목 PID $BUSY 끝 기다림 ${i}s"; fi; fi
[ -f $S/pids.env ] && bash $D/down_c2.sh
if [ -f $S/guards.env ]; then source $S/guards.env; for p in $MG $DG $MR; do kill $p 2>/dev/null; done; fi
if [ -f $O/screen_inhibit.env ]; then source $O/screen_inhibit.env; kill $INHIB $INHIB_CHILD 2>/dev/null; fi
v=$(awk '{print $NF}' $O/idle_delay_before.txt 2>/dev/null); gsettings set org.gnome.desktop.session idle-delay ${v:-300}
log "CARLA $(ps -eo comm | grep -c '^CarlaUE4-Linux') 컨테이너 $(docker ps -q | wc -l), idle-delay $(gsettings get org.gnome.desktop.session idle-delay), 화면 막기 남음 [$(for p in $INHIB $INHIB_CHILD; do kill -0 $p 2>/dev/null && echo -n "$p "; done)], $(tail -1 $S/server.log)"
