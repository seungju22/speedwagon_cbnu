# 성주 / 셔틀 제어 v2 (중간발표 판)

담당: 제어, GitHub. 속도 정책·정류장 정차·안전 감시·비상정지.

> 검증 범위: 소스 빌드 Autoware 플래닝 시뮬레이터 + 팀 지도 v3.3d에서만 시험함.
> CARLA 0.9.15 + Autoware 1.9.0 컨테이너(i1_aw)에서는 아직 시험하지 않음.

## 파일
| 파일 | 하는 일 |
|---|---|
| nodes/shuttle_node.py | 호출 처리, 구간별 속도 상한, 정류장 접근 감속(30 m 전 8 km/h, 직전 2 km/h), 고착 시 경로 재설정, 대기 지점 복귀(RETURN_HOME) |
| nodes/safety_supervisor.py | 10 Hz 안전 감시. 경로 회랑(차 반폭 1.0 m + 여유 0.5 m, 보행자 +1.0 m) 안 물체의 충돌 예상 시간(TTC)으로 4단계 대응, 정지 유지(HOLD) |
| tools/share_bounds.py | Lanelet2 지도의 반대 차선 경계 공유·끝점 통일. 없으면 정지 물체를 우회하지 못함 |
| tools/map_check.py | 지도 경계·정류장 위치 검사 |
| config/autoware_launch_control.patch | autoware_launch 설정 변경(AEB 점군 입력, PID, 정지 장애물 회피, path_optimizer) |
| docs/safety_test/ | 안전 감시 시험 보고서와 시나리오 그림 8장 |

## 안전 감시 단계 (safety_supervisor)
| 조건 | 동작 |
|---|---|
| TTC < 4.5 s | 10 km/h 이하로 제한 |
| TTC < 2.5 s | 2.5 m/s² 감속 |
| TTC < 1.2 s | 속도 제한 0 + vehicle_cmd_gate 비상정지 |
| 정지 뒤 물체가 회랑에 남음 | 정지 유지(HOLD). 단계를 낮추기 전 0.8 s 유지 |

물체는 회전한 직사각형으로 판정함(원으로 보면 옆 물체를 정면으로 오판).
라벨과 상관없이 회랑 안 물체를 보므로, Autoware 모듈이 거르는 UNKNOWN 클러스터 객체에도 반응함.

## 제어 4층 구조
1. 임무·속도: shuttle_node
2. 경로 계획: Autoware(정지 장애물 반대 차선 우회, 커브 감속)
3. 안전 감시: safety_supervisor
4. 최종 차단: vehicle_cmd_gate 외부 비상정지

## 잰 결과 (플래닝 시뮬레이터, 가상 물체·정답 위치 기준)
- 정류장 정차 오차 0.06~0.16 m (6회)
- 안전 감시 ON 시험 7개 모두 최소 간격 1.6 m 이상, 감시 OFF는 0 m로 통과
- 107분 로그 중 정상 주행(CRUISE) 97%
- 정지 차량 우회 성공(share_bounds.py 적용 뒤 경계 공유 0 → 554건)

## 설정 변경 적용
소스 빌드 Autoware(main) 기준 patch임. 1.9.0 컨테이너에는 같은 값을 override 파일로 옮겨야 함(진행 예정).

    cd ~/autoware/src/launcher/autoware_launch
    git apply ~/speedwagon_cbnu/성주/v2/config/autoware_launch_control.patch

## 남은 일 (CARLA 통합)
- 찬일 loop8_carla와 역할 나누기: 노드 이름이 둘 다 shuttle_node. 운행(호출·경로)은 loop8, 속도 정책·안전 감시·비상정지는 성주 쪽으로 정리 예정
- 입력 바꾸기: RViz 더미 → 규민 LiDAR 클러스터링 객체, 위치 정답값 → 브리지
- 스프린터 차량 기준으로 TTC·감속 재조정
- 규민 handoff4 docs/handoff_planning.md의 계획 쪽 질문(가로지르는 UNKNOWN 물체, 횡단보도 감속, 목표 앞 정지) 반영

## 실행 환경 메모
소스 빌드 Autoware에서 acados의 libosqp.so가 ROS osqp_vendor와 충돌해 motion_planning_container가 죽는 문제가 있었음.
/opt/acados/lib/libosqp.so를 이름만 바꿔 가려서 해결함.
