# 성주 답: 1216_control A·B 고친 것 (12/16 저녁)

고친 파일: `control/safety_supervisor.py`, `shuttle/control_loop.py`(가짜 시뮬이 같은 HOLD 규칙을 쓰게), 새 시험 `tests/test_supervisor_1216.py`.
`python3 -m pytest -q tests` → **80개 통과** (원래 72 + 새 8). 판단(`shuttle/core.py`)은 손대지 않음.

## 기록을 다시 보고 알게 된 것 (A)

`gt_objects_excerpt.csv` 의 차 19825 는 **셔틀 쪽으로 마주 오다가**(y 565 → 573) 셔틀 앞 왼쪽에서 2초쯤 섰고(sim 320.4~322.1),
다시 출발해 셔틀 왼쪽을 지나갔음. 가장 가까울 때 중심 거리 3.16 m (sim 324.85).
그러니까 A 는 "서 있는 차에 박음"이라기보다 **마주 오는 차가 잠깐 선 사이에 HOLD 가 궤적 변화로 풀리고, 둘이 동시에 출발해 가까이 스쳐 지나간 것**으로 보임.
gap 0.8 m 는 그 순간 궤적 기준 계산값. 영상에서 실제로 닿았는지 한 번 더 봐 줘. 어느 쪽이든 아래 고친 것으로 둘 다 막힘.

## 고친 것

| 보고 제안 | 한 것 | 설정 (`set` 으로 바꿀 수 있음) |
|---|---|---|
| A 필수: HOLD 해제에 "물체가 움직였는지" | HOLD 를 건 물체 자리를 기억. 그 물체가 1 m 안에 그대로 있으면 **궤적이 바뀌어도 HOLD 유지**(`HOLD_KEEP`). 해제는 막는 것이 **1.5 s 연속** 없을 때만. 새 궤적이 그 물체 옆을 1 m 넘는 틈으로 끝까지 지나가면(진짜 우회) 풀어 줌 | `hold_keep_r 1.0`, `hold_clear_s 1.5`, `hold_pass_gap 1.0` |
| A 필수: 궤적과 상관없는 앞 상자 | 앞범퍼 앞 6 m, 옆 `half_width+margin` 상자 안 물체는 궤적 투영과 상관없이 정지 대상 | `near_box 1`, `near_len 6.0` |
| A 필수: `so > 궤적 길이` 를 회랑 밖으로 보지 않기 | 물체 판정 때 궤적 끝을 끝 방향으로 15 m 늘려서 봄 (커브·접근 감속은 원래 궤적 그대로) | `path_ext 15.0` |
| A 권장: 접촉 잠금 | `contact_gap` 0.5 → 1.0. HOLD 풀고 3 s 안에 같은 자리 물체로 EMERGENCY 이면 잠금 | `contact_gap`, `relatch_s 3.0` |
| A 확인용 tick 기록 | `tick.csv` 끝에 `path_len, obj_s, obj_l` 3칸 추가 | |
| B 필수: 마주 오는 물체 규칙 | 진행 방향 반대로 1 m/s 넘게 오거나(`vo_al < -1`), 차가 경로와 150° 넘게 마주 보고 서 있으면: 옆 틈(차체끼리, `abs(lo)-ext_lat-half_width`)이 마주 오는 차는 0.1 m, 서 있는 차는 0.3 m 이상일 때 **CAUTION(10 km/h)만** (사유 `ONCOMING:id side=..m`). 가까우면(앞 5 m 안) 셔틀 기준 옆 거리도 같이 봄 | `oncoming 1`, `oncoming_gap 0.1`, `oncoming_gap_static 0.3`, `oncoming_yaw_deg 150` |
| B 필수: 속도 0 물체 속도 추정 | 기록으로 돌려 보면 `VelEst` 계산 자체는 맞음 (-3.8 m/s 나옴). 노드에서 안 맞은 이유로 의심되는 것 둘을 고침: ① 메시지가 띄엄띄엄 오면(부하) 0.6 s 만에 기록을 버리고 4개를 모아야 해서 못 맞춤 → **같은 id 먼저 잇기**, 기록 1 s 유지, 3개면 계산, 위치 문턱은 지난 시간에 맞춰 넓힘 ② 시각을 벽시계로 씀 → **메시지 stamp(시뮬 시각)** 사용 | |

`margin` 은 그대로 (0.5).

## 옆 틈 기준값 메모

보고서 시험 B(옆 2.1 m)는 차체끼리 틈이 2.1 − 0.95 − 1.0 = **0.15 m**, C(1.8 m)는 **−0.15 m**(겹침).
그래서 마주 오는 차 기준을 0.3 이 아니라 **0.1 m** 로 둠. 너무 붙는다 싶으면 `set oncoming_gap 0.3` (그러면 B 도 BRAKE 됨).

## CARLA 확인

`tools/tour_life.sh` → `tools/auto_demo.py --keep` 뒤
`docker exec i1_aw grep -E "EMERGENCY|HOLD|ONCOMING" /tmp/safety_supervisor.log`
기대: 마주 오는 차는 `ONCOMING` + CAUTION, `HOLD OFF` 는 "1.5s 동안 없음" 사유로만.
