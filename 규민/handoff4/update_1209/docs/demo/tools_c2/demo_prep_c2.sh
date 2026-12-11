#!/bin/bash
# 세션107 c2: docs/demo/tools_c/demo_prep_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: docs/demo/tools_b/demo_prep_b.sh 사본. 바꾼 것: 도구 자리 tools_c(up_c·memguard_c·deadline_guard_c·memrec_c·setup_world_c·precheck_c), 기록 $L
# 순서: 회차 시작 전 확인 -> 화면 꺼짐 막기(이미 켠 것이 있으면 그것을 씀, PID·자식 PID 를 screen_inhibit.env) -> up_c.sh(CARLA) -> 감시 셋 -> 월드 v5.0
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh
log() { echo "$(date +%T) prep $*" | tee -a $O/demo.log; }
# c2: CARLA 가 이미 떠 있어도 화면 막기·감시는 켬(사용자 결정 5). 확인·CARLA·월드만 건너뜀
UP=0; if [ -f $S/pids.env ] && source $S/pids.env && kill -0 "$CARLA" 2>/dev/null; then UP=1; log "CARLA 이미 떠 있음(PID $CARLA): 화면 막기·감시만 켬"; fi
[ $UP = 0 ] && { bash $D/precheck_c2.sh > $O/precheck_prep.txt 2>&1 || { log "회차 시작 전 확인 못 넘음: $(grep BAD $O/precheck_prep.txt | head -2 | tr '\n' ' ')"; exit 4; }; }
[ $UP = 0 ] && rm -f $S/DOWN_DONE $S/MEMSTOP $S/DEADLINE_STOP
[ -f $O/idle_delay_before.txt ] || gsettings get org.gnome.desktop.session idle-delay > $O/idle_delay_before.txt
gsettings set org.gnome.desktop.session idle-delay 0
if [ -f $O/screen_inhibit.env ] && source $O/screen_inhibit.env && kill -0 "$INHIB" 2>/dev/null; then IP=$INHIB; IC=$INHIB_CHILD
else
gnome-session-inhibit --inhibit idle:suspend --reason demo_c sleep 43200 > /dev/null 2>&1 & IP=$!
sleep 1; IC=$(ps -o pid= --ppid $IP | tr -d ' ' | tr '\n' ' ')
echo -e "INHIB=$IP\nINHIB_CHILD=\"${IC% }\"" > $O/screen_inhibit.env
fi
log "화면 막기 PID $IP 자식 [$IC], idle-delay $(cat $O/idle_delay_before.txt) -> 0"
[ $UP = 1 ] && { bash $D/guards_c2.sh; exit 0; }
bash $D/up_c2.sh || { log "up_c2.sh 멈춤(가용 10 GiB 밑 등, $S/server.log)"; exit 5; }
source $S/pids.env; kill -0 $CARLA 2>/dev/null || { log "CARLA 안 뜸"; exit 5; }
rm -f $S/deadline.txt; bash $D/guards_c2.sh   # c2: 감시 띄우기를 guards_c2.sh 하나로(없는 것만 띄움)
log "CARLA $CARLA INH $INH"
bash $D/setup_world_c2.sh 0 "시연 동결 판(v5.0 회색)" && echo v50 > $O/world_now.txt || { log "setup_world 0 실패"; exit 6; }
log "월드 v5.0 끝: $(tail -1 $S/setup_0.log | cut -c1-120)"
