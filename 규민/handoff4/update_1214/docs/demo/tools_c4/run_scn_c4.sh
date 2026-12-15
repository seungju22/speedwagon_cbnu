#!/bin/bash
# 12/14 c4: tools_c2/run_scn_c2.sh 사본(그대로 둠). 바꾼 것: 회차 스크립트 s112_run_loop_scn.sh(PW_ALLOW_BAT=1 기본: AC 0 이어도 회차를 막지 않고 기록), 기동 확인 실패 뒤 다시 부르기도 c4
# 12/6 c2: docs/demo/tools_c/run_scn_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 12/5: logs/s105b/carla/run_scn.sh 사본(도구 자리 tools_c). 바꾼 것: 회차 스크립트 s106_run_loop_scn.sh, OUTD=$DEMO_OUTD,
#   기동 확인 실패 뒤 다시 띄울 때 출발 문을 그대로 두고 GATE_TAG=처음 이름(106 판은 기동 확인이 출발 문 앞이라 GO 전에 다시 띄움)
# 회차 하나(동결 판 인자 + 시나리오). 환경 변수 원문을 $S/runs.txt 에. 사용: run_scn_c.sh <TAG> <설명>
source ~/campus_mobility_sim/docs/demo/tools_c4/common_c4.sh; TAG=$1
export MAP_COMPOSE=${MAP_COMPOSE:-$C/integration/config/s96c_v33zb_map.override.yaml} XODR_HOST=${XODR_HOST:-$C/map/maps/v326/cbnu_campus_v326.xodr}
export MAP_PATH=${MAP_PATH:-/home/aw/s96c_maps3zb/OpenDriveMap} PLATFORMS=${PLATFORMS:-$C/map/data/shuttle_platforms_v33k_r1_sprinter.yaml}
export ROUTE_FILE=${ROUTE_FILE:-$C/map/data/routes/circulation_v33k_r1_sprinter.yaml} MAP_HOST=${MAP_HOST:-$C/integration/maps/s96c_v33zb/OpenDriveMap/lanelet2_map.osm}
export VEH_COMPOSE=${VEH_COMPOSE:-$C/integration/config/s90e_sprinter_brmap.override.yaml} LSTATE=${LSTATE:-$S/layers_state_v2nobus_v326s98.json}
export ONROAD_POLY=${ONROAD_POLY:-$C/integration/config/s90e_onroad_v411.json} POLYS=${POLYS:-s93b_facility_polygons_v414.json}
export OUTD=$DEMO_OUTD STOPSEC=${STOPSEC:-60} SCN_DEFS=${SCN_DEFS:-$C/perception/scenarios/scenarios_v5.json}
export EXPECT_LL=${EXPECT_LL:-4f35823f} WORLD_MARK=${WORLD_MARK:-$S/world_mark} RUN_VER="${RUN_VER:-도로망 v3.26 · Lanelet2 v3.3zb · 정류장 v4 · 30쌍 v4.1 · 레이어 v4.17 + 건물 v5.0}"
RL=$T/s112_run_loop_scn.sh; export PW_ALLOW_BAT=${PW_ALLOW_BAT:-1}   # c4: 배터리 허용 판
echo "$(date +%T) run $TAG ($2) env: $(env | grep -E '^(LSTATE|MAP_COMPOSE|MAP_PATH|MAP_HOST|XODR_HOST|ROUTE_FILE|PLATFORMS|ONROAD_POLY|VEH_COMPOSE|SPAWN_OVR|LOOP_SEGS|POLYS|OUTD|STOPSEC|SCN_[A-Z_]*|SPEED_KMH|RAIN|CLMIN|FACSWAP|BRECTS|CAM|GATE_DIR|GATE_TAG)=' | tr '\n' ' ') bash $RL $TAG p_main_north clustering ${SCENE:-scn} 0 0" >> $S/runs.txt
bash $RL $TAG p_main_north clustering ${SCENE:-scn} 0 0 > $S/run_$TAG.out 2>&1
echo "$(date +%T) $TAG done" >> $S/runs.txt
SK=$L/startchk_$TAG.txt
if [ -s $SK ] && grep -q ' ok 0' $SK && [ "${RETRY_DONE:-0}" = 0 ]; then
  echo "$(date +%T) $TAG 기동 확인 실패 -> Autoware 만 다시 띄움(${TAG}r, 출발 문 이름 $TAG): $(cat $SK)" >> $S/runs.txt
  RETRY_DONE=1 GATE_TAG=$TAG bash $D4/run_scn_c4.sh ${TAG}r "$2 (기동 확인 실패 뒤 다시)"; exit $?
fi
if [ -s $SK ] && grep -q ' ok 0' $SK; then echo "$(date +%T) $TAG 기동 확인 두 번째도 실패 -> 멈춤" >> $S/runs.txt; echo "$TAG $(cat $SK)" >> $S/STARTFAIL; exit 3; fi
exit 0
