#!/bin/bash
# 시연·확인용: CARLA 창 + Autoware(RViz 켬)를 같이 띄움. shuttle_carla_up.sh 와 같은 설정에 화면만 켬
# 다 뜨면("준비 끝") 다른 터미널에서 bash shuttle_carla_run.sh -> 버튼 패널까지 3화면
# 끝낼 때: 이 터미널 Ctrl+C 뒤 bash demo_down.sh
C=~/campus_mobility_sim; I=$C/integration; T=$I/docs/tools; PY=$C/.venv-carla/bin/python
S='source /opt/autoware/setup.bash;'; TAG=${1:-demo}; mkdir -p $I/logs/s59
SPAWN=379.399,-885.908,0.30,0.0,0.0,-144.18   # 정문 안쪽 (CARLA 좌표)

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
if [[ "$MAPNAME" == *OpenDriveMap* ]]; then
  echo "[2/5] 캠퍼스 월드 이미 올라가 있음 ($MAPNAME)"
else
  echo "[2/5] 캠퍼스 월드 올리는 중 (지금 맵: ${MAPNAME:-연결 안 됨})..."
  $PY $C/map/scripts/load_campus_world.py || { echo "월드를 못 올렸습니다. CARLA 창이 떴는지 확인하세요."; exit 1; }
fi

# 3. Autoware (팀 기동 스크립트를 rviz:=true 로만 바꿔서 씀)
echo "[3/5] Autoware 띄우는 중 (RViz 켬)..."
xhost +local: > /dev/null 2>&1    # 컨테이너 RViz 가 이 화면에 창을 띄우도록
sed 's/rviz:=false/rviz:=true/' $T/s59_aw_up.sh > /tmp/aw_up_rviz_$TAG.sh
$PY $T/i5_cleanup.py
MAP_COMPOSE=$I/config/s77_v33d_map.override.yaml MAP_PATH=/home/aw/s77_maps/OpenDriveMap \
SMAP=sensor_mapping_nocam_pps545k.yaml bash /tmp/aw_up_rviz_$TAG.sh $TAG 0.05 $SPAWN &
for i in $(seq 1 60); do docker ps --format '{{.Names}}' | grep -q i1_aw && break; sleep 2; done

# 4. 정답 측위·객체 (shuttle_carla_up.sh 와 같음)
echo "[4/5] 컨테이너 뜸, 정답 측위·객체 켜는 중..."; sleep 8
docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/i3_tools/i3_gt_localizer.py > /home/aw/i4_logs/i5_gt_$TAG.log 2>&1"
docker exec -u 1000:1000 -d i1_aw bash -c "$S python3 -u /home/aw/gt_perception/gt_objects/gt_objects2.py --mode car --log /home/aw/gt_logs/s59_obj_$TAG.csv > /home/aw/i4_logs/s59/gtobj_$TAG.log 2>&1"
for i in $(seq 1 90); do grep -q "^pub 1 " $I/logs/i5_gt_$TAG.log 2>/dev/null && break; sleep 3; done
for i in $(seq 1 30); do EP=$(docker exec i1_aw pgrep -f '[e]mpty_objects_publisher' | head -1); [ -n "$EP" ] && break; sleep 2; done
[ -n "$EP" ] && docker exec i1_aw kill $EP

# 5. CARLA 창이 셔틀을 따라가게
echo "[5/5] CARLA 카메라가 셔틀을 따라가게 함"
$PY $C/follow_cam.py 14 > $I/logs/follow_cam_$TAG.log 2>&1 &
echo
echo "준비 끝. 이 터미널은 닫지 말고, 다른 터미널에서:"
echo "  bash ~/speedwagon_cbnu/찬일2/v4/shuttle_carla_run.sh"
echo "RViz 에서 셔틀 표시: Add -> By topic -> /shuttle/markers -> MarkerArray"
wait
