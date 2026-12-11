#!/bin/bash
# 세션107 c2(사용자 결정 5): 감시 셋(memguard_c2·deadline_guard_c2·memrec_c2)을 '없는 것만' 띄움. CARLA 를 메뉴 밖(손 명령 A 등)에서 띄웠어도 0 번이 늘 감시를 켬
# guards.env 의 PID 가 살아 있으면 그대로 두고, 죽었거나 없으면 새로 띄워 그 PID 를 적음. deadline.txt 가 없거나 지났으면 지금 + DEMO_DEADLINE_MIN(기본 180) 분
# 전원 감시: memrec_c2 가 5 s 마다 AC 를 적고 0 이면 $S/power.log 에 한 줄(규칙 8: 회차 도중 빠지면 경고와 기록만)
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh
MG=; DG=; MR=; [ -f $S/guards.env ] && source $S/guards.env
alive() { [ -n "$1" ] && kill -0 "$1" 2>/dev/null; }
rm -f $S/DOWN_DONE   # memrec·deadline 은 DOWN_DONE 이 있으면 바로 끝남(지난 내림 표시)
dl=$(cat $S/deadline.txt 2>/dev/null || echo 0); [ $dl -gt $(date +%s) ] || echo $(( $(date +%s) + ${DEMO_DEADLINE_MIN:-180}*60 )) > $S/deadline.txt
new=""
alive "$MG" || { nohup bash $D/memguard_c2.sh > /dev/null 2>&1 & MG=$!; new="$new memguard"; }
alive "$DG" || { nohup bash $D/deadline_guard_c2.sh > /dev/null 2>&1 & DG=$!; new="$new 상한"; }
alive "$MR" || { nohup bash $D/memrec_c2.sh > /dev/null 2>&1 & MR=$!; new="$new memrec"; }
echo -e "MG=$MG\nDG=$DG\nMR=$MR" > $S/guards.env
echo "$(date +%T) 감시 memguard $MG, 상한 $DG($(date -d @$(cat $S/deadline.txt) +%T)), memrec $MR. 새로 띄움:${new:- 없음(모두 살아 있음)}" | tee -a $O/demo.log
