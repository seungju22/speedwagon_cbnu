#!/bin/bash
# 셔틀이 안 움직일 때 원인을 가르는 점검 (Autoware 컨테이너 안 또는 ROS 를 source 한 터미널에서)
#   bash tools/check_autoware.sh
# 위에서부터 처음 [X] 가 나온 곳이 원인일 가능성이 큼
t() { timeout 3 ros2 topic echo --once "$@" 2>/dev/null; }
ok() { echo "  [O] $*"; }
ng() { echo "  [X] $*"; }

echo "1) 위치 추정"
P=$(t /localization/kinematic_state --field pose.pose.position)
[ -n "$P" ] && ok "kinematic_state 나옴: $(echo $P | tr '\n' ' ')" || ng "/localization/kinematic_state 없음 -> 초기 위치(init by gnss) / 브리지 확인"

echo "2) 경로"
RS=$(t /api/routing/state --field state)
case "$RS" in
  *2*) ok "경로 SET" ;; *3*) ok "도착(ARRIVED)" ;; *1*) ng "경로 UNSET -> 셔틀 노드가 경로를 못 걸었음 (정류장 좌표가 차선 위인지, 노선 파일이 차에 맞는지)" ;;
  *) ng "/api/routing/state 없음 -> Autoware AD API 가 안 떴음" ;;
esac
TR=$(t /planning/scenario_planning/trajectory --field points --no-arr 2>/dev/null)
[ -n "$TR" ] && ok "궤적(trajectory) 나옴" || ng "궤적 없음 -> 경로 계획 실패: 맵 연결이 끊겼거나 차 크기(vehicle_info) 때문에 주행 가능 영역을 벗어남"

echo "3) 자율주행 모드"
OM=$(t /api/operation_mode/state --field mode)
echo "$OM" | grep -q 2 && ok "AUTONOMOUS" || ng "자율주행 아님 (mode=$OM) -> 차가 완전히 서 있어야 전환됨. 패널 retry"

echo "4) 제어 명령"
AC=$(t /control/command/control_cmd --field longitudinal.acceleration)
[ -n "$AC" ] && ok "가속 명령 $AC m/s2" || ng "/control/command/control_cmd 없음"
V=$(t /vehicle/status/velocity_status --field longitudinal_velocity)
[ -n "$V" ] && ok "차 속도 $V m/s" || ng "/vehicle/status/velocity_status 없음 -> 브리지 확인"
echo "   가속 명령이 + 인데 속도가 0 이면 -> 가속 지도(accel_map)가 차에 안 맞음 (스프린터면 규민 s76_sprinter.override.yaml 을 썼는지)"

echo "5) 인지 (유턴 판단용)"
N=$(timeout 3 ros2 topic echo --once ${SHUTTLE_OBJECTS_TOPIC:-/perception/object_recognition/objects} --field objects 2>/dev/null | grep -c "object_id")
[ -n "$N" ] && ok "물체 $N 개" || ng "물체 토픽 없음 -> 유턴 판단은 '물체 없음'으로 돎"

