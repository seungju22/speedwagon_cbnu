#!/bin/bash
# 동결 판(규민 handoff4, 11/27)으로 CARLA + Autoware 를 띄움. 운행은 안 함 (판단 v5 가 함)
#   판: 도로망 v3.26, Lanelet2 v3.3zb, 승강장 v33k, 스프린터(조향 0.77, 새 브레이크 지도 s90e)
#   규민 run_frozen.sh 와 같은 설정에서 "구간 차례로 달리기"만 뺀 것
# 먼저 규민 인계 설치(한 번만): cp -r 규민/handoff2/. handoff3/. handoff4/. ~/campus_mobility_sim/  (handoff4 README)
# 다 뜨면("준비 끝") 다른 터미널에서 bash ~/speedwagon_cbnu/찬일2/v5/run_all.sh   (판단 + 성주 안전 감시 + 패널)
# 끝낼 때: 이 터미널 Ctrl+C 뒤 bash ~/speedwagon_cbnu/찬일2/v4/demo_down.sh
#
# 고를 것 (환경 변수)
#   PERCEPTION=gt (기본)      정답 객체(gt_objects2 --mode car) 를 /perception/object_recognition/objects 로. 판단·안전 감시 시험용
#   PERCEPTION=clustering     동결 판과 같은 LiDAR 클러스터링 + 시설 점 지움. 정답은 /perception/gt/objects 로 비교용
#   WORLD=1                   월드·레이어(지면·나무·건물 v4.14/v4.17/v5.0)를 처음부터 올림 (규민 run_frozen.sh world 와 같음, 오래 걸림)
#   RVIZ=0                    RViz 끔 (메모리 아낄 때. 노트북 가용 12.7 GiB 에서 둘 다 켜면 1.4~4 GiB 까지 내려감)
#   옛 판(v3.3d): MAP_COMPOSE=$I/config/s77_v33d_map.override.yaml MAP_PATH=/home/aw/s77_maps/OpenDriveMap XODR=<v3.x xodr> 그리고 run_all.sh 에 SHUTTLE_MAP=v33d
C=~/campus_mobility_sim; I=$C/integration; T=$I/docs/tools; PY=$C/.venv-carla/bin/python
S='source /opt/autoware/setup.bash;'; TAG=${1:-demo}; mkdir -p $I/logs/s59
SPAWN=${SPAWN_OVR:-381.359,-888.625,0.30,0.0,0.0,-144.18}   # 정문 안쪽 승강장 (CARLA 좌표 = 노선 1번 목표, run_frozen.sh 와 같음)
MAP_COMPOSE=${MAP_COMPOSE:-$I/config/s96c_v33zb_map.override.yaml}; MAP_PATH=${MAP_PATH:-/home/aw/s96c_maps3zb/OpenDriveMap}
XODR=${XODR:-$C/map/maps/v326/cbnu_campus_v326.xodr}
VEH_COMPOSE=${VEH_COMPOSE:-$(cd "$(dirname "$0")" && pwd)/config/autoware/v5_sprinter_cw.override.yaml}   # [12/16] 성주: 규민 s90e_sprinter_brmap + 횡단보도·차선변경 UNKNOWN 무시. 예전 것: VEH_COMPOSE=$I/config/s90e_sprinter_brmap.override.yaml
PERCEPTION=${PERCEPTION:-gt}
for f in $MAP_COMPOSE $XODR $VEH_COMPOSE $T/s59_aw_up.sh; do
  [ -f "$f" ] || { echo "없음: $f  -> 규민 handoff2·3·4 를 ~/campus_mobility_sim 에 복사했는지 확인 (handoff4 docs/handoff/README.md)"; exit 1; }
done

# 1. CARLA 서버 (창 모드, 낮은 화질). 이미 떠 있으면 그대로 씀
if pgrep -f CarlaUE4-Linux-Shipping > /dev/null; then
  echo "[1/5] CARLA 이미 실행 중"
else
  echo "[1/5] CARLA 띄우는 중 (창 모드)..."
  (cd ~/carla/CARLA_0.9.15 && nohup ./CarlaUE4.sh -quality-level=Low -windowed -ResX=1000 -ResY=620 \
     > $I/logs/carla_$TAG.log 2>&1 &)
  for i in $(seq 1 60); do
    $PY -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(2); c.get_server_version()" 2>/dev/null && break
    sleep 3
  done
fi

# 2. 캠퍼스 월드 (OpenDriveMap 이 아니면 올림)
MAPNAME=$($PY -c "import carla; c=carla.Client('localhost',2000); c.set_timeout(20); print(c.get_world().get_map().name)" 2>/dev/null)
if [[ "$MAPNAME" == *OpenDriveMap* ]] && [ "${WORLD:-0}" != 1 ]; then
  echo "[2/5] 캠퍼스 월드 이미 올라가 있음 ($MAPNAME)"
else
  echo "[2/5] 캠퍼스 월드 올리는 중 (지금 맵: ${MAPNAME:-연결 안 됨})..."
  $PY $C/map/scripts/load_campus_world.py --xodr $XODR || { echo "월드를 못 올렸습니다. CARLA 창이 떴는지 확인하세요."; exit 1; }
  if [ "${WORLD:-0}" = 1 ]; then   # 규민 run_frozen.sh world 와 같은 레이어
    W=$I/logs/handoff; mkdir -p $W; LS=$W/layers_state.json; rm -f $LS
    $PY $C/map/scripts/place_campus_layers_s66.py --layers ground,trees --repr 나 --seed 49 --ground-mesh Plane --mesh-sizes $C/map/docs/logs/s51_bench/mesh_sizes.json --xodr $XODR --trees-layout $C/map/data/layers_v414/trees_layout_s90f.csv --layout $C/map/data/layers_v417/buildings_layout_v417.csv --layout2 $C/map/data/layers_v417/buildings_layout_tier2_v417.csv --state $LS
    $PY $C/docs/handoff/tools/c_layers.py --file $C/map/data/layers_v414/layers_v414.json --tag v414_$TAG --skip deco_pit,deco_walk$([ -n "$TOUR" ] && echo ,deco_gate)   # [sungju 12/16q] tour: gate comes with facades
    $PY $C/docs/handoff/tools/c_layers.py --file $C/map/data/layers_v417/layers_v417_ground.json --tag v417_$TAG
    if [ -n "$TOUR" ]; then   # [sungju 12/16q] Gyumin presentation world (facades + decorations)
      if [ "$TOUR" = 16 ]; then BL=bld51_base,r01_B,r02_B,r03_B,r04_B,r05_B,r06_B,r07_B,r08_B,r09_B,r10_B,r11_B,r12_B,r13_B,r14_B,r15_B,r16_B,gate_B
      else BL=bld51_base,r01_B,r02_B,r03_A,r04_A,r05_A,r06_A,r07_B,r08_A,r09_A,r10_A,r11_A,r12_A,r13_A,r14_A,r15_A,r16_A,gate_B; fi
      echo "[2/5] tour world TOUR=$TOUR (facades + 957 decorations)"
      $PY $C/docs/handoff/tools/c_layers.py --file $C/map/data/layers_v51b/layers_v51b.json --layers $BL --tag bld51_$TAG
      $PY $C/docs/handoff/tools/c_layers.py --file $C/map/data/layers_v51f/layers_v51f_extra.json --tag ext51f_$TAG
    else
      $PY $C/docs/handoff/tools/c_layers.py --file $C/map/data/layers_v50/layers_v50.json --layers bld50 --tag bld_$TAG
    fi
  fi
fi

# 3. Autoware (팀 기동 스크립트를 rviz:=true 로만 바꿔서 씀)
echo "[3/5] Autoware 띄우는 중 (지도 v3.3zb, 인지 $PERCEPTION, RViz ${RVIZ:-1})..."
xhost +local: > /dev/null 2>&1    # 컨테이너 RViz 가 이 화면에 창을 띄우도록
if [ "${RVIZ:-1}" = 1 ]; then sed 's/rviz:=false/rviz:=true/' $T/s59_aw_up.sh > /tmp/aw_up_rviz_$TAG.sh
else cp $T/s59_aw_up.sh /tmp/aw_up_rviz_$TAG.sh; fi
[ "$PERCEPTION" = clustering ] && export PERCEPTION=clustering || unset PERCEPTION
$PY $T/i5_cleanup.py
MAP_COMPOSE=$MAP_COMPOSE MAP_PATH=$MAP_PATH \
VEH_COMPOSE=$VEH_COMPOSE VEHICLE_TYPE=vehicle.mercedes.sprinter \
SMAP=s74_sensor_mapping_van_pick.yaml bash /tmp/aw_up_rviz_$TAG.sh $TAG 0.05 $SPAWN &
for i in $(seq 1 60); do docker ps --format '{{.Names}}' | grep -q i1_aw && break; sleep 2; done

# 4. 정답 측위·객체 (shuttle_carla_up.sh 와 같음)
echo "[4/5] 컨테이너 뜸, 정답 측위·객체 켜는 중..."; sleep 8
docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/i3_tools/i3_gt_localizer.py > /home/aw/i4_logs/i5_gt_$TAG.log 2>&1"
GTTOPIC=""; [ "$PERCEPTION" = clustering ] && GTTOPIC="--topic /perception/gt/objects"
docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/gt_perception/gt_objects/gt_objects2.py --mode car $GTTOPIC --lidar=-0.229,0.0,2.130 --log /home/aw/gt_logs/s59_obj_$TAG.csv > /home/aw/i4_logs/s59/gtobj_$TAG.log 2>&1"
for i in $(seq 1 90); do grep -q "^pub 1 " $I/logs/i5_gt_$TAG.log 2>/dev/null && break; sleep 3; done
if [ "$PERCEPTION" = clustering ]; then   # 동결 판처럼 정류장·건물 시설 점 지움
  POLYS=s93b_facility_polygons_v414.json BRECTS=s97_building_rects_v50.json bash $C/perception/tools/s97_fac_swap.sh $TAG > /dev/null 2>&1
else
  for i in $(seq 1 30); do EP=$(docker exec i1_aw pgrep -f '[e]mpty_objects_publisher' | head -1); [ -n "$EP" ] && break; sleep 2; done
  [ -n "$EP" ] && docker exec i1_aw kill $EP
fi

# 5. CARLA 창이 셔틀을 따라가게
echo "[5/5] CARLA 카메라가 셔틀을 따라가게 함"
$PY $C/follow_cam.py 14 > $I/logs/follow_cam_$TAG.log 2>&1 &
echo
echo "준비 끝. 이 터미널은 닫지 말고, 다른 터미널에서:"
echo "  bash ~/speedwagon_cbnu/찬일2/v5/run_all.sh        (판단 + 성주 안전 감시 + 패널)"
echo "  또는 판단만: bash ~/speedwagon_cbnu/찬일2/v5/run_v5.sh"
echo "RViz 에서 셔틀 표시: Add -> By topic -> /shuttle/markers -> MarkerArray"
wait
