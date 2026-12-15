#!/bin/bash
# 12/14 c4: docs/demo/demo_menu_c3.sh 사본(c3 는 그대로). 바꾼 것은 "c4:" 주석 줄. 12/13 결정 두 가지
# c4: (1) 배터리로 돎: 메뉴의 AC 0 막음을 알림으로 바꿈. 회차는 tools_c4/demo_item_c4.sh -> run_scn_c4.sh -> s112_run_loop_scn.sh(PW_ALLOW_BAT=1)
#         회차 시작 전 확인 precheck_c4(AC 0 을 BAD 로 안 봄), 미리 띄우기 demo_prep_c4. 그 밖의 도구는 tools_c2 그대로
# c4: (2) ⑦ 직접 돌아다니기(tools_c4/explore_c4.py, 방향키 운전·걷기·하늘). 월드는 ⑤ 와 같은 둘러보기 판(EXPLORE_WORLD 기본 v51f, 예비 v51e)
#         ⑤ 는 '예비'. PRESET 기본 "1 7"(① 끝 -> Autoware 내림 -> 월드 v5.1f -> ⑦ 준비). ⑦ 은 Autoware 가 내려간 뒤에만 뜸(도구도 ego_vehicle·i1_aw·다른 틱이면 안 뜸)
#         EXPLORE_ARGS 로 도구 인자(예 "--res 960x540 --scale 1.333"). --auto 면 ⑦ 을 --selftest 로
# c4: (3) 0 번이 전원 기록(batlog_c4.sh, 10 s, <기록>/batlog.csv)을 켜고 9 번이 끔(PID 는 <기록>/carla/batlog.env)
# c4: (4) 기록 자리 기본 s112(tools_c4/common_c4.sh)
# 12/7 c3: docs/demo/demo_menu_c2.sh 사본(c2 는 그대로). 도구는 tools_c2 그대로 부름. 바꾼 것은 "c3:" 주석 줄만
# c3: (1) ⑤ 월드 기본 v5.1f(v5.1d + layers_v51f/layers_v51f_extra.json, v5.1e 몫 포함). TOUR_WORLD=v51e·v51d 면 지난 판. TOUR_DMAX=150|80|40 면 steps_v51f.csv 단계 2~4
# c3: (2) 기록 자리 기본은 tools_c2/common.sh 대로(s107). 이번 세션은 DEMO_OUTD=s108 을 줘서 부름
# 12/6 c2: docs/demo/demo_menu_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# c2: (1) 0 번이 CARLA 가 이미 떠 있어도 화면 막기·감시(memguard·시간 상한·memrec+AC)를 켬(tools_c2/guards_c2.sh, 결정 5)
# c2: (2) ⑤ 월드 기본 v5.1e(v5.1d + 둘러보기 꾸밈 layers_v51e_extra.json). TOUR_WORLD=v51d 면 지난 판. TOUR_DMAX=30|20|12 면 steps_v51e.csv 단계 2~4
# c2: (3) --bigcam <배율>(또는 CAMSCALE): ①~④ 시연 카메라 창만 키워 그림. 센서는 640x360 그대로(결정 6), 창 = 640x360 x 배율
# c2: (4) PRESET 기본 "1 5"(결정 2, 107): ① 라이브 기본, 시연 5~6분이면 ① -> ⑤, 3~4분이면 ① 만(⑤ 는 슬라이드 영상). 아래 14째 줄 무렵 "5 2" 주석은 c 판 설명
# 12/5 시연 메뉴 c 판(demo_menu_b.sh 는 그대로 둠). b 에서 바꾼 것(결정 2·5)
#   (1) ①~④ 출발 전 확인(기동 확인 약 25~35 s)을 '미리 띄워 두기' 단계로 앞당김: 회차 스크립트 s106 판이 기동 확인 ok 1 뒤에만 READY
#   (2) 결과 줄을 Autoware 내리기 전에 찍음: 회차 스크립트가 요약을 먼저 만들고 출발 문에 DONE_<tag> 를 쓰면 메뉴가 바로 결과 줄.
#       Autoware 내리기는 뒤에서 이어지고, 다음 항목 준비(초기화)는 그 항목 프로세스가 끝난 뒤에 시작(busy.env)
#   (3) 도구는 모두 docs/demo/tools_c(로그 폴더 사본을 안 부름). 기록 자리 integration/logs/$DEMO_OUTD(기본 s106)/demo
#   (4) 녹화: --arm 에도 --rec 를 주면 ① 이 찍힘(105b 16:50 고침 그대로). 항목 녹화는 DONE 때 끔
# 번호: 0 미리 띄우기(CARLA·감시·월드 v5.0·발표 세트 첫 항목 준비)  1~5 항목  6 비상  r<번호> 그 항목 준비만  9 다 끄기  q 나가기
# 사람 없이: demo_menu_c.sh --seq 5,2 [--auto] [--label R1] [--rec <폴더>] [--noarm]   /   준비만: demo_menu_c.sh --arm 5
#   PRESET(발표 세트 차례, 기본 "5 2" = 결정 1: ⑤ 기본, ② 시간이 허락하면). b 판 차례는 PRESET="1 2 5"
source ~/campus_mobility_sim/docs/demo/tools_c4/common_c4.sh; RUNS=$O/demo_runs.jsonl   # c4
SEQ=""; AUTO=0; LABEL=live; REC=""; ARM=""; NOARM=0; PRESET=${PRESET:-"1 7"}   # c4: ① -> ⑦. c2: 결정 2(107): ① 라이브 기본, 시간 5~6분이면 ① -> ⑤
while [ $# -gt 0 ]; do case $1 in --seq) SEQ=$2; shift;; --auto) AUTO=1;; --label) LABEL=$2; shift;; --rec) REC=$2; shift;; --arm) ARM=$2; shift;; --noarm) NOARM=1;; --bigcam) export CAMSCALE=$2; shift;; esac; shift; done
log() { echo "$(date +%T) $*" >> $O/demo.log; }
say() { printf '\r\033[K%s\n' "$*"; log "$*"; }
av() { awk '/MemAvailable/{print int($2/1024)}' /proc/meminfo; }
acv() { cat /sys/class/power_supply/ADP1/online 2>/dev/null; }
batp() { cat /sys/class/power_supply/BAT0/capacity 2>/dev/null; }   # c4
powline() { [ "$(acv)" = 1 ] && echo "AC" || echo "배터리 $(batp)%"; }   # c4
carla_up() { [ -f $S/pids.env ] && source $S/pids.env && kill -0 "$CARLA" 2>/dev/null; }
stopped() { [ -f $S/MEMSTOP ] || [ -f $S/DEADLINE_STOP ]; }
NAMES=("" "① 순환 구간 1" "② B2 돌발 보행자" "③ C1 앞 자전거" "④ B6 정류장 앞 무리" "⑤ 둘러보기 길(예비)" "⑥ 비상 Autoware 다시" "⑦ 직접 돌아다니기")   # c4
# 준비 상태: $O/armed.env (N 항목, TAG, ITEMPID 항목 프로세스, T_READY). ⑤ 는 TAG 없음
armed_n() { [ -f $O/armed.env ] && (source $O/armed.env; echo $N); }
ensure_world() {   # $1 = v50 | v51d. 결정 3: 초기화마다 월드를 다시 올림($2=keep 이면 같은 판일 때 안 올림, 미리 띄우기 바로 뒤)
  local now; now=$(cat $O/world_now.txt 2>/dev/null)
  [ "$2" = keep ] && [ "$now" = "$1" ] && return 0
  say "초기화: 월드 $1 다시 올림(약 40 s)" >&2; rm -f $O/world_now.txt
  if [ "$1" = v50 ]; then bash $D/setup_world_c2.sh 0 "시연 월드 v5.0" >&2 || return 1
  elif [ "$1" = v51e ]; then STEPS=map/data/layers_v51d/steps_v51d.csv EXTRA=map/data/layers_v51e/layers_v51e_extra.json EXTRA_DMAX=$TOUR_DMAX bash $D/setup_world_c2.sh ${V51D_STEP:-1} "시연 둘러보기 v5.1e${TOUR_DMAX:+(길 $TOUR_DMAX m 안)}" >&2 || return 1   # c2
  elif [ "$1" = v51f ]; then STEPS=map/data/layers_v51d/steps_v51d.csv EXTRA=map/data/layers_v51f/layers_v51f_extra.json EXTRA_DMAX=$TOUR_DMAX bash $D/setup_world_c2.sh ${V51D_STEP:-1} "시연 둘러보기 v5.1f${TOUR_DMAX:+(길 $TOUR_DMAX m 안)}" >&2 || return 1   # c3: v5.1f
  else STEPS=map/data/layers_v51d/steps_v51d.csv bash $D/setup_world_c2.sh ${V51D_STEP:-1} "시연 둘러보기 v5.1d" >&2 || return 1; fi
  echo $1 > $O/world_now.txt
}
watch_line() {   # $1 PID, $2 이름, $3 TAG, $4 끝 표시 파일(12/5: 있으면 그 파일이 생길 때 멈춤): 끝날 때까지 상태 한 줄
  local t0=$(date +%s) ph
  while kill -0 $1 2>/dev/null && { [ -z "$4" ] || [ ! -f "$4" ]; }; do
    ph=$(tail -1 $L/phase_$3.txt 2>/dev/null | cut -c1-30); [ -f $L/phase_${3}r.txt ] && ph="되살림 $(tail -1 $L/phase_${3}r.txt | cut -c1-24)"
    printf '\r\033[K[%s] %s | %ds | 가용 %sMiB | %s' "$2" "${ph:-준비}" $(( $(date +%s) - t0 )) $(av) "$(powline)"
    sleep 2
  done; printf '\r\033[K'
}
cancel_armed() {   # 준비된 Autoware 항목이 있으면 CANCEL -> 회차 스크립트가 평소 순서로 내림
  [ -f $O/armed.env ] || return 0; local N TAG ITEMPID; source $O/armed.env; rm -f $O/armed.env
  [ -n "$ITEMPID" ] && kill -0 $ITEMPID 2>/dev/null || return 0
  say "준비된 ${NAMES[$N]} 취소(평소 순서로 내림)"; touch $G/CANCEL_$TAG
  for i in $(seq 1 150); do kill -0 $ITEMPID 2>/dev/null || break; sleep 1; done; log "취소 기다림 ${i}s"
}
wait_busy() {   # 12/5: 결과 줄 뒤 Autoware 를 내리는 중인 앞 항목이 끝날 때까지(최대 240 s). 초기화와 겹치지 않게
  [ -f $O/busy.env ] || return 0; local BUSY BTAG t0=$(date +%s); source $O/busy.env; rm -f $O/busy.env
  [ -n "$BUSY" ] && kill -0 $BUSY 2>/dev/null || return 0
  while kill -0 $BUSY 2>/dev/null && [ $(( $(date +%s) - t0 )) -lt 240 ]; do
    printf '\r\033[K[내림] 앞 항목 Autoware 내리는 중 | %ds | 가용 %sMiB | %s' $(( $(date +%s) - t0 )) $(av) "$(powline)"; sleep 2; done; printf '\r\033[K'
  log "앞 항목 $BTAG 내림 기다림 $(( $(date +%s) - t0 ))s$(kill -0 $BUSY 2>/dev/null && echo ', 아직 안 끝남(초기화가 컨테이너를 내림)')"
}
arm() {   # $1 항목: 초기화(결정 3 순서) 뒤 준비. 걸린 초를 $O/arm_s.txt 에
  local n=$1 t0=$(date +%s) keep=$2 tag P i
  cancel_armed
  wait_busy
  bash $D/demo_aw_down_c2.sh "$(cat $O/last_tag.txt 2>/dev/null)" || { say "CARLA 죽음(초기화 중): 9 번(끄기) 뒤 0 번(미리 띄우기)부터"; return 9; }
  carla_up || { say "CARLA 안 떠 있음"; return 9; }
  stopped && { say "멈춤 표시 있음(MEMSTOP·DEADLINE_STOP): 새 항목 안 띄움"; return 1; }
  [ "$(acv)" = 1 ] || say "알림: 배터리 $(batp)% 로 진행(c4)"   # c4: 막지 않음
  if [ $n = 7 ]; then   # c4: ⑦ 은 둘러보기 판 월드
    ensure_world ${EXPLORE_WORLD:-v51f} $keep || { say "실패: ${EXPLORE_WORLD:-v51f} 못 올림"; return 1; }
    echo -e "N=7\nTAG=\nITEMPID=\nT_READY=$(date +%s)" > $O/armed.env
  elif [ $n = 5 ]; then
    ensure_world ${TOUR_WORLD:-v51f} $keep || { say "실패: ${TOUR_WORLD:-v51f} 못 올림"; return 1; }   # c3: 기본 v5.1f(c2 는 v5.1e)
    echo -e "N=5\nTAG=\nITEMPID=\nT_READY=$(date +%s)" > $O/armed.env
  else
    ensure_world v50 $keep || { say "실패: 월드 못 올림"; return 1; }
    tag="d${LABEL}_${n}_$(date +%H%M%S)"; echo "$n $tag" > $O/last_item.txt; echo $tag > $O/last_tag.txt
    REC_DIR=$REC bash $D4/demo_item_c4.sh $n $tag > $O/item_$tag.out 2>&1 & P=$!   # 12/4 16:50 고침: 녹화 폴더를 넘김(리허설 2 에서 ①② 녹화가 안 켜짐)
    echo -e "N=$n\nTAG=$tag\nITEMPID=$P\nT_READY=" > $O/armed.env
    log "arm $n tag $tag item pid $P"
    while kill -0 $P 2>/dev/null && [ ! -f $G/READY_$tag ]; do
      printf '\r\033[K[준비 %s] Autoware 기동 | %ds | 가용 %sMiB | %s' "${NAMES[$n]}" $(( $(date +%s) - t0 )) $(av) "$(powline)"; sleep 2; done; printf '\r\033[K'
    [ -f $G/READY_$tag ] || { say "실패: ${NAMES[$n]} 준비 중 회차 도구가 끝남(item_$tag.out)"; rm -f $O/armed.env; return 1; }
    sed -i "s/^T_READY=.*/T_READY=$(date +%s)/" $O/armed.env
  fi
  echo $(( $(date +%s) - t0 )) > $O/arm_s.txt
  say "준비 끝: ${NAMES[$n]}($(( $(date +%s) - t0 )) s, 가용 $(av)MiB). 번호 $n 을 누르면 바로 시작"
}
go_aw() {   # 준비된 Autoware 항목에 GO, 끝까지
  local N TAG ITEMPID T_READY tp t2 rt sk; source $O/armed.env; rm -f $O/armed.env
  tp=$(date +%s); touch $G/GO_$TAG; log "GO $TAG"
  watch_line $ITEMPID "${NAMES[$N]}" $TAG $G/DONE_$TAG; t2=$(date +%s)   # 12/5: DONE(결과 파일 다 됨)이나 항목 끝에서 멈춤
  if kill -0 $ITEMPID 2>/dev/null; then echo -e "BUSY=$ITEMPID\nBTAG=$TAG" > $O/busy.env; else wait $ITEMPID 2>/dev/null; fi
  rt=$TAG; [ -f $L/startchk_${TAG}r.txt ] && rt=${TAG}r
  sk=$(grep -o 'time [0-9:]*' $L/startchk_$rt.txt 2>/dev/null | cut -d' ' -f2)
  say "$(python3 $D/demo_result.py --item $N --tag $rt --logs $L --out $RUNS --extra label=$LABEL item_tag=$TAG arm_s=$(cat $O/arm_s.txt 2>/dev/null) press_to_result_s=$((t2-tp)) press=$(date -d @$tp +%T) startchk_time=${sk:-none} revived=$([ $rt != $TAG ] && echo 1 || echo 0) min_avail_MiB=$(minav $tp $t2))"
  say "  누른 뒤 결과까지 $((t2-tp)) s$([ $rt != $TAG ] && echo ", 기동 확인 실패 -> Autoware 만 다시 띄운 회차(${rt})")$([ -f $O/busy.env ] && echo ", Autoware 는 뒤에서 내리는 중")"
}
minav() { awk -F, -v a=$(date -d @$1 +%T) -v b=$(date -d @$2 +%T) 'NR>1 && $1>=a && $1<=b {if(m==""||$2<m)m=$2} END{print m}' $L/memrec.csv 2>/dev/null; }
go_tour() {   # ⑤: 월드 v5.1e(c2 기본) 준비된 상태에서 창 띄움 -> Space -> 끝
  local tag="d${LABEL}_5_$(date +%H%M%S)" tp t2 P K="" RP=""; rm -f $O/armed.env
  tp=$(date +%s); say "⑤ 둘러보기 창이 뜨면 Space 로 시작, Esc 로 끝(약 135 s)"
  SDL_VIDEO_WINDOW_POS=${TOURPOS:-40,80} DISPLAY=${DISPLAY:-:0} $PY $C/integration/docs/tools/s104_tour.py --tag $tag --shots $O/tour_shots_$tag --log $O/tour_$tag.csv > $O/tour_$tag.out 2> $O/tour_$tag.err & P=$!
  echo "TOUR=$P" > $O/pids_$tag.env
  [ "$AUTO" = 1 ] && { python3 $D/demo_xkey.py --name "CBNU 둘러보기 길" --key space --wait 90 > $O/xkey_$tag.out 2>&1 & K=$!; echo "XKEY=$K" >> $O/pids_$tag.env; }
  if [ -n "$REC" ]; then
    ( for i in $(seq 1 90); do X=$(xwininfo -root -tree 2>/dev/null | grep 'CBNU 둘러보기 길' | grep -o '0x[0-9a-f]*' | head -1); [ -n "$X" ] && break; sleep 1; done
      [ -z "$X" ] && exit 0
      exec gst-launch-1.0 -e ximagesrc xid=$X use-damage=false ! video/x-raw,framerate=10/1 ! videoconvert ! vp8enc deadline=1 cpu-used=8 target-bitrate=2500000 ! webmmux ! filesink location=$REC/item5_$tag.webm > $O/rec_$tag.log 2>&1 ) & RP=$!
    echo "REC=$RP" >> $O/pids_$tag.env
  fi
  watch_line $P "${NAMES[5]}" $tag; wait $P; t2=$(date +%s)
  [ -n "$K" ] && { kill -0 $K 2>/dev/null && kill $K; }
  [ -n "$RP" ] && { kill -INT $RP 2>/dev/null; for i in 1 2 3 4 5; do kill -0 $RP 2>/dev/null || break; sleep 1; done; kill -0 $RP 2>/dev/null && kill $RP; }
  grep '^{' $O/tour_$tag.out | tail -1 > $O/tour_$tag.json
  say "$(python3 $D/demo_result.py --item 5 --tag $tag --logs $L --tour $O/tour_$tag.json --out $RUNS --extra label=$LABEL item_tag=$tag arm_s=$(cat $O/arm_s.txt 2>/dev/null) press_to_result_s=$((t2-tp)) press=$(date -d @$tp +%T) xkey="$(cat $O/xkey_$tag.out 2>/dev/null | tail -1)" min_avail_MiB=$(minav $tp $t2))"
  say "  누른 뒤 결과까지 $((t2-tp)) s"
}
batlog_on() {   # c4: 전원 기록(살아 있으면 그대로)
  local BL=; [ -f $S/batlog.env ] && source $S/batlog.env; [ -n "$BL" ] && kill -0 $BL 2>/dev/null && return 0
  nohup bash $D4/batlog_c4.sh $L/batlog.csv 10 > /dev/null 2>&1 & echo "BL=$!" > $S/batlog.env; log "전원 기록 PID $! -> $L/batlog.csv"; }
batlog_off() { local BL=; [ -f $S/batlog.env ] && source $S/batlog.env; [ -n "$BL" ] && kill $BL 2>/dev/null && log "전원 기록 $BL 끔"; return 0; }
go_explore() {   # c4: ⑦ 직접 돌아다니기. 둘러보기 판 월드가 올라간 상태에서 창 띄움 -> 사람이 운전 -> Esc
  local tag="d${LABEL}_7_$(date +%H%M%S)" tp t2 P ST=""; rm -f $O/armed.env
  [ "$AUTO" = 1 ] && ST=--selftest
  tp=$(date +%s); say "⑦ 직접 돌아다니기: 창을 한 번 누르고 방향키. Tab 모드, H 키 도움말, Esc 끝$([ -n "$ST" ] && echo ' (자가 시험 60 s)')"
  SDL_VIDEO_WINDOW_POS=${TOURPOS:-40,80} DISPLAY=${DISPLAY:-:0} $PY $D4/explore_c4.py --tag $tag --shots $O/explore_shots_$tag --log $O/explore_$tag.csv $ST $EXPLORE_ARGS > $O/explore_$tag.out 2> $O/explore_$tag.err & P=$!
  echo "EXPLORE=$P" > $O/pids_$tag.env; echo $P > $O/explore_pid.txt
  watch_line $P "${NAMES[7]}" $tag; wait $P; t2=$(date +%s)
  grep '^{' $O/explore_$tag.out | tail -1 > $O/explore_$tag.json
  local line; line=$(python3 -c "
import json,sys
try: r=json.load(open(sys.argv[1]))
except Exception: print('실패 ⑦ 결과 없음'); sys.exit()
if r.get('refused'): print('안 뜸 ⑦', r['refused']); sys.exit()
ok=r.get('selftest_pass', True) and not r.get('error')
print(('성공' if ok else '실패'), '⑦ 돌아다니기 %s s, FPS 평균 %s 1 s 최저 %s, 끊김 %s, 배터리 %s -> %s%%, 부딪힘 %s%s' % (r.get('wall_s'), r.get('fps_mean'), r.get('fps_min_1s'), r.get('stalls_over_0_25s'), r.get('bat_start'), r.get('bat_end'), r.get('hits'), (', 자가 시험 '+('통과' if r.get('selftest_pass') else '못 넘음')) if 'selftest_pass' in r else ''))" $O/explore_$tag.json)
  say "$line"; echo "{\"item\": 7, \"tag\": \"$tag\", \"press\": \"$(date -d @$tp +%T)\", \"press_to_result_s\": $((t2-tp)), \"min_avail_MiB\": \"$(minav $tp $t2)\", \"result\": $(cat $O/explore_$tag.json 2>/dev/null || echo null)}" >> $RUNS
  say "  누른 뒤 끝까지 $((t2-tp)) s"
}
next_of() { local p=0 x; for x in $PRESET; do [ $p = 1 ] && { echo $x; return; }; [ "$x" = "$1" ] && p=1; done; }
item() {   # $1 번호
  local n=$1 tp nx
  case $n in
    0) bash $D4/precheck_c4.sh > /dev/null || { say "precheck_c4 BAD(precheck_c4.txt)"; return 1; }; bash $D4/demo_prep_c4.sh && batlog_on && arm ${PRESET%% *} keep; return ;;   # c4   # c3: v5.1f 확인을 앞에 붙임(demo_prep_c2 안의 c2 확인도 그대로 돎)
    9) bash $D/demo_down_c2.sh; batlog_off; rm -f $O/armed.env; return ;;   # c4: 전원 기록도 끔
    r[1-57]) carla_up && arm ${n#r}; return ;;   # c4: r7
  esac
  carla_up || { say "CARLA 안 떠 있음: 0 번 먼저"; return 1; }
  stopped && { say "멈춤 표시 있음(MEMSTOP·DEADLINE_STOP): 새 항목 안 띄움"; return 1; }
  [ "$(acv)" = 1 ] || say "알림: 배터리 $(batp)% 로 진행(c4)"   # c4: 막지 않음
  [ $n = 6 ] && { read n _ < $O/last_item.txt 2>/dev/null || { say "⑥: 앞에 돌린 Autoware 항목 없음"; return 1; }; say "⑥ 비상: ${NAMES[$n]} 를 Autoware 다시 띄워 돌림"; [ "$(armed_n)" = $n ] || cancel_armed; }
  case $n in 1|2|3|4|5|7) ;; *) say "번호 0~7, r1~r5·r7, 9"; return 1;; esac   # c4
  log "item $n label $LABEL avail $(av) armed $(armed_n)"
  if [ "$(armed_n)" != $n ]; then tp=$(date +%s); say "${NAMES[$n]} 준비 안 됨: 초기화 + 기동부터"; arm $n || return 1; log "준비 안 된 항목 준비 $(( $(date +%s)-tp ))s"; fi
  if [ $n = 7 ]; then go_explore; elif [ $n = 5 ]; then go_tour; else go_aw; fi   # c4
  nx=$(next_of $n); [ "$NOARM" = 0 ] && [ -n "$nx" ] && { say "다음 발표 항목 ${NAMES[$nx]} 준비(초기화)"; arm $nx || return 1; }
  return 0   # 12/4 16:15 고침: 다음 항목이 없을 때 종료 코드 1 이 나와 --seq 가 '실패' 로 찍음
}
[ -n "$ARM" ] && { arm $ARM; exit $?; }
if [ -n "$SEQ" ]; then
  T0=$(date +%s); log "seq $SEQ label $LABEL auto $AUTO rec ${REC:-없음} preset $PRESET"
  for n in ${SEQ//,/ }; do item $n || { say "차례 멈춤: $n 실패"; break; }; done
  say "차례 $SEQ 끝: 전체 $(( $(date +%s) - T0 )) s"; wait_busy; exit 0   # 12/5: 마지막 항목이 내리는 중이면 끝날 때까지
fi
while true; do
  echo "0 미리 띄우기 | 1 순환 | 7 돌아다니기 | 5 둘러보기(예비) | 2 B2 | 추가 3 C1 · 4 B6 | 6 비상 | r번호 준비 | 9 끄기 | q | $(powline)"   # c4
  read -r -p "번호(준비: $(armed_n)): " k; [ "$k" = q ] && break; item "$k"
done
