#!/bin/bash
# 12/14 c4: tools_c2/demo_item_c2.sh 사본(그대로 둠). 바꾼 것: 회차를 tools_c4/run_scn_c4.sh(배터리 허용)로. 나머지(카메라·흰 점선·wwatch·녹화)는 tools_c2 그대로
# 12/6 c2: docs/demo/tools_c/demo_item_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 12/5: docs/demo/tools_b/demo_item_b.sh 사본. 바꾼 것: 도구 자리 tools_c(로그 폴더 사본을 안 부름), 회차 run_scn_c.sh(s106 회차 스크립트),
#   wwatch 는 tools_c/wwatch.py(OUTD=<기록>/carla), 계획 파일 tools_c/plans, 녹화는 출발 문 DONE 이 생기면 바로 끔(결과 줄과 같이 끝남)
# c2: 시연 카메라를 tools_c2/chase_cam_c2.py(--scale: 창만 키움, 센서 해상도 그대로)로
# Autoware 항목 하나(①~④)를 시연 카메라 창과 함께. 출발 문 READY 까지 가고 메뉴가 GO 를 주면 주행. 사용: demo_item_c.sh <1|2|3|4> <TAG>
#   도우미(흰 점선·카메라·wwatch·녹화) PID 는 $O/pids_<TAG>.env 에 적고 그 PID 로만 끔. REC_DIR 를 주면 카메라 창을 GO 뒤부터 vp8 webm
source ~/campus_mobility_sim/docs/demo/tools_c4/common_c4.sh; N=$1; TAG=$2; P=$D/plans
set -a; source $C/integration/config/s91b_demo_live.env; set +a
export FACSWAP=s97_fac_swap.sh BRECTS=s97_building_rects_v50.json SCN_NO_NEXT_LAP=1 SCN_DEFS=$C/perception/scenarios/scenarios_v5.json
export MAP_COMPOSE=$C/integration/config/s96c_v33zb_map.override.yaml XODR_HOST=$C/map/maps/v326/cbnu_campus_v326.xodr MAP_PATH=/home/aw/s96c_maps3zb/OpenDriveMap
export MAP_HOST=$C/integration/maps/s96c_v33zb/OpenDriveMap/lanelet2_map.osm LSTATE=$S/layers_state_v2nobus_v326s98.json STOPSEC=${STOPSEC:-120} OFFSEC=99999
export VEH_COMPOSE=$C/integration/config/s90e_sprinter_brmap.override.yaml
export GATE_DIR=${GATE_DIR-$G}   # 출발 문. 빈 값을 주면 문 없이 바로 주행
case $N in
  1) export SCENE=none LOOP_SEGS=$P/segs_L1.txt SPAWN_OVR=381.359,-888.625,0.30,0.0,0.0,-144.18; W="① 순환 구간 1(정문 안쪽 -> 양성재 정류장)" ;;
  2) export SCENE=scn SCN_PLAN=$P/c_b2.txt SCN_START_SEG=3 LOOP_SEGS=$P/segs_3.txt SPAWN_OVR=890.607,-341.257,0.30,0.0,0.0,35.61; W="② B2 돌발 보행자(구간 3)" ;;
  3) export SCENE=scn SCN_PLAN=$P/c1.txt SCN_START_SEG=2 LOOP_SEGS=$P/segs_2.txt SPAWN_OVR=213.943,-550.964,0.30,0.0,0.0,65.86; W="③ C1 앞 자전거(구간 2)" ;;
  4) export SCENE=scn SCN_PLAN=$P/b6.txt SCN_START_SEG=4 LOOP_SEGS=$P/segs_4.txt SPAWN_OVR=572.856,-566.148,0.30,0.0,0.0,-152.91; W="④ B6 정류장 앞 무리(구간 4)" ;;
  *) echo "항목 $N 없음"; exit 2 ;;
esac
echo "$(date +%T) demo_item $N $TAG ($W) env: $(env | grep -E '^(SCENE|LOOP_SEGS|SPAWN_OVR|SCN_[A-Z_]*|FACSWAP|BRECTS|MAP_COMPOSE|VEH_COMPOSE|STOPSEC|RES|REC_DIR)=' | tr '\n' ' ')" >> $S/runs.txt
OUTD=$DEMO_OUTD/carla $PY $D/wwatch.py $TAG 0 0 --cam-r 0 --tmax 8000 > $S/wwatch_$TAG.log 2>&1 & WW=$!
$PY $T/s85_draw_lines.py --data $C/map/data/center_lines/center_lines_v33t_all.json --kinds white_dashed --period 10 > $O/draw_$TAG.log 2>&1 & DP=$!
SDL_VIDEO_WINDOW_POS=${CAMPOS:-40,80} DISPLAY=${DISPLAY:-:0} $PY $D/chase_cam_c2.py --res ${RES:-640x360} --scale ${CAMSCALE:-1} --tmax 5000 --log $O/cam_$TAG.csv > $O/cam_$TAG.out 2>&1 & CP=$!
echo -e "WW=$WW\nDRAW=$DP\nCAM=$CP" > $O/pids_$TAG.env
RP=""
if [ -n "$REC_DIR" ]; then
  mkdir -p $REC_DIR
  ( for i in $(seq 1 ${GATE_MAX:-7200}); do [ -z "$GATE_DIR" ] || [ -f $GATE_DIR/GO_$TAG ] || [ -f $GATE_DIR/GONE_$TAG ] && break; sleep 1; done   # GO 뒤부터 녹화
    [ -n "$GATE_DIR" ] && [ ! -f $GATE_DIR/GO_$TAG ] && exit 0
    for i in $(seq 1 600); do X=$(xwininfo -root -tree 2>/dev/null | grep 'CBNU 셔틀 추적' | grep -o '0x[0-9a-f]*' | head -1); [ -n "$X" ] && break; sleep 1; done
    [ -z "$X" ] && { echo "창 못 찾음" > $O/rec_$TAG.log; exit 0; }
    exec gst-launch-1.0 -e ximagesrc xid=$X use-damage=false ! video/x-raw,framerate=10/1 ! videoconvert ! vp8enc deadline=1 cpu-used=8 target-bitrate=1500000 ! webmmux ! filesink location=$REC_DIR/item${N}_$TAG.webm > $O/rec_$TAG.log 2>&1 ) & RP=$!
  echo "REC=$RP" >> $O/pids_$TAG.env
  # 12/5: DONE(결과 파일 다 됨)이 생기면 녹화만 먼저 끔(gst 는 -e 라 SIGINT 에 파일을 닫음)
  ( while kill -0 $RP 2>/dev/null; do [ -f $GATE_DIR/DONE_$TAG ] && { kill -INT $RP 2>/dev/null; break; }; sleep 1; done ) & RW=$!; echo "RECWATCH=$RW" >> $O/pids_$TAG.env
fi
bash $D4/run_scn_c4.sh $TAG "시연 $W"; RC=$?
[ -n "$RP" ] && kill -INT $RP 2>/dev/null
kill -INT $CP $DP 2>/dev/null; sleep 3; kill -0 $CP 2>/dev/null && kill $CP; kill -0 $DP 2>/dev/null && kill $DP
kill -INT $WW 2>/dev/null; sleep 2
[ -n "$RP" ] && { for i in 1 2 3 4 5; do kill -0 $RP 2>/dev/null || break; sleep 1; done; kill -0 $RP 2>/dev/null && kill $RP; }
[ -n "$RW" ] && { kill -0 $RW 2>/dev/null && kill $RW; }
echo "$(date +%T) demo_item $N $TAG 끝 rc $RC, 도우미 끔(PID $WW $DP $CP ${RP:-} ${RW:-})" >> $S/runs.txt
exit $RC
