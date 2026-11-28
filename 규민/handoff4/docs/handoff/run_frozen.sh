#!/bin/bash
# 동결 판(11/27)으로 순환 한 바퀴 돌리기. 팀원 인계용.
# 판: 도로망 v3.26 · Lanelet2 v3.3zb · 정류장 v4 · 30쌍 v4.1 · 레이어 v4.17 + 건물 v5.0(회색) · 스프린터 · 조향 0.77 · 클러스터링(최소 점 5, 추적 속도 끔)
# 먼저 CARLA 를 띄워 둠: ~/carla/CARLA_0.9.15/CarlaUE4.sh -RenderOffScreen -quality-level=Low
# 사용: run_frozen.sh <회차 이름> [world]
#   world 를 주면 월드·레이어를 처음부터 올린 뒤 달림(CARLA 를 새로 띄웠을 때, 판을 바꿨을 때)
#   구간 파일은 LOOP_SEGS(기본 순환 6구간), 출발 자리는 SPAWN_OVR(기본 정문 안쪽 승강장)
# 기록: integration/logs/$OUTD(기본 handoff) 와 integration/logs/i5_*_<회차 이름>.*
set -e
C=~/campus_mobility_sim; cd $C; PY=$C/.venv-carla/bin/python; TAG=${1:?회차 이름}
export OUTD=${OUTD:-handoff}; W=$C/integration/logs/$OUTD; mkdir -p $W
LS=$W/layers_state.json
if [ "$2" = world ]; then
  rm -f $LS   # 지난 월드의 상태 파일이 있으면 레이어 놓기가 멈춤
  touch $W/world_mark
  $PY map/scripts/load_campus_world.py --xodr map/maps/v326/cbnu_campus_v326.xodr
  $PY map/scripts/place_campus_layers_s66.py --layers ground,trees --repr 나 --seed 49 --ground-mesh Plane --mesh-sizes map/docs/logs/s51_bench/mesh_sizes.json --xodr map/maps/v326/cbnu_campus_v326.xodr --trees-layout map/data/layers_v414/trees_layout_s90f.csv --layout map/data/layers_v417/buildings_layout_v417.csv --layout2 map/data/layers_v417/buildings_layout_tier2_v417.csv --state $LS
  $PY docs/handoff/tools/c_layers.py --file map/data/layers_v414/layers_v414.json --tag v414_$TAG --skip deco_pit,deco_walk
  $PY docs/handoff/tools/c_layers.py --file map/data/layers_v417/layers_v417_ground.json --tag v417_$TAG
  $PY docs/handoff/tools/c_layers.py --file map/data/layers_v50/layers_v50.json --layers bld50 --tag bld_$TAG
fi
set +e
set -a; source $C/integration/config/s91b_demo_live.env; set +a
export MAP_COMPOSE=$C/integration/config/s96c_v33zb_map.override.yaml MAP_PATH=/home/aw/s96c_maps3zb/OpenDriveMap
export MAP_HOST=$C/integration/maps/s96c_v33zb/OpenDriveMap/lanelet2_map.osm XODR_HOST=$C/map/maps/v326/cbnu_campus_v326.xodr
export PLATFORMS=$C/map/data/shuttle_platforms_v33k_r1_sprinter.yaml ROUTE_FILE=$C/map/data/routes/circulation_v33k_r1_sprinter.yaml
export VEH_COMPOSE=$C/integration/config/s90e_sprinter_brmap.override.yaml ONROAD_POLY=$C/integration/config/s90e_onroad_v411.json
export POLYS=s93b_facility_polygons_v414.json FACSWAP=s97_fac_swap.sh BRECTS=s97_building_rects_v50.json
export LOOP_SEGS=${LOOP_SEGS:-$C/integration/config/s90e_seg_L.txt} SPAWN_OVR=${SPAWN_OVR:-381.359,-888.625,0.30,0.0,0.0,-144.18}
export LSTATE=$LS STOPSEC=${STOPSEC:-120} OFFSEC=99999 EXPECT_LL=4f35823f WORLD_MARK=$W/world_mark RUN_VER="동결 판 v3.26·v3.3zb·v4·v4.1·v4.17+v5.0"
# 시연 화면(뒤 따라가는 카메라·흰 점선)은 integration/logs/s99/carla/live.sh 참고. 여기서는 주행만
bash $C/integration/docs/tools/s99_run_loop_scn.sh $TAG p_main_north clustering none 0 0
echo "끝: 요약 $W/sum_$TAG.txt, 회차 전 확인 $W/preflight_$TAG.txt, 기동 확인 $W/startchk_$TAG.txt"
