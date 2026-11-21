#!/bin/bash
# demo_up.sh 로 띄운 것 정리: 추적 카메라 -> 브리지(자차·센서 지움) -> 컨테이너 -> 남은 액터 -> CARLA
C=~/campus_mobility_sim; T=$C/integration/docs/tools; PY=$C/.venv-carla/bin/python
pkill -INT -f follow_cam.py
if docker ps --format '{{.Names}}' | grep -qx i1_aw; then
  BR=$(docker exec i1_aw pgrep -f "[a]utoware_carla_interface/lib/autoware_carla_interface/autoware_carla_interface" | head -1)
  [ -n "$BR" ] && docker exec i1_aw kill -INT $BR
  for i in $(seq 1 15); do docker exec i1_aw kill -0 $BR 2>/dev/null || break; sleep 1; done
  docker stop -t 20 i1_aw
fi
$PY $T/i5_cleanup.py
[ "$1" = keep-carla ] || pkill -INT -f CarlaUE4-Linux-Shipping
sleep 2; echo "남은 것: CARLA $(pgrep -fc CarlaUE4-Linux-Shipping), 컨테이너 $(docker ps -q | wc -l)"
