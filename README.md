# SPEEDWAGON: 캠퍼스 자율주행 셔틀

충북대학교 지능로봇공학과 · 프로그래밍 프로젝트 · 최종발표 2026. 12. 17

충북대 캠퍼스를 그대로 옮긴 가상 캠퍼스(CARLA 0.9.15)에서, **부르면 오고 눌린 정류장에만 서는 수요응답형 자율주행 셔틀**을
Autoware 1.9.0으로 운행한다. 지도·인지, 경로 계획·판단, 제어(안전 감시)를 셋이 나눠 만들고 마지막 2주에 하나로 합쳤다.

- 최종 발표자료: [docs/final/SPEEDWAGON_최종발표.pptx](docs/final/SPEEDWAGON_최종발표.pptx) (53장, 과제 목차 7개 순서)
- 시연 영상: [전체 시연 3배속](docs/final/demo_전체시연_3배속.mp4) · [길 막은 사람 비켜 가기](docs/final/demo_비켜가기.mp4) · [급한 꺾임 막힘 풀기](docs/final/demo_막힘풀기.mp4)

| | |
|---|---|
| 노선 | 정류장 6곳(정문 안쪽, 양성재, 후문 안쪽, 도서관 남문, 도서관 북문, 개성재), 한 바퀴 3,430 m |
| 셔틀 | 스프린터 밴(12인승) 1대, 최고 15 km/h (사람이 타 있어도 같음) |
| 운행 | 정류장에서 호출(▼), 차 안에서 내릴 곳·하차벨·문 버튼. 눌린 정류장에만 서고, 가는 길이면 먼저 태움 |
| 환경 | Ubuntu 22.04, ROS 2 Humble, CARLA 0.9.15, Autoware 1.9.0(도커), Python |

## 팀과 역할

| 이름 | 담당 | 폴더 |
|---|---|---|
| 황규민 | 지도 · 인지 · 실행 도구 | [규민/](규민/README.md) |
| 박찬일 | 경로 계획 · 판단 (셔틀 노드, 버튼 패널) | [찬일2/](찬일2/README.md) (최종 판 [찬일2/v5](찬일2/v5/README.md)) |
| 남성주 | 제어(안전 감시) · GitHub | [성주/](성주/README.md) |

## 전체 구성

```
 CARLA 0.9.15 (충북대 캠퍼스 지도, 스프린터, LiDAR, 교내 차·학생)
     │ 센서                                   ▲ 차량 명령
     ▼                                        │
 인지 (LiDAR 클러스터링 / 시연은 정답 객체)    │
     │ 물체                                   │
     ▼                                        │
 Autoware 1.9.0 (갈 길·속도 계획, 핸들·가감속) ──┘
     ▲ 목표·경로                ▲ 속도 제한 · 비상정지
     │                          │
 셔틀 노드 (판단) ◀── 버튼 패널   안전 감시 (앞을 따로 보고, 막힘 풀기 · 비켜 가기)
```

- 판단(`찬일2/v5/shuttle/`)은 Autoware AD API만 써서 플래닝 시뮬레이터와 CARLA에서 같은 코드로 돈다
- 안전 감시(`찬일2/v5/control/safety_supervisor.py`)는 Autoware와 따로 앞을 보고 5단계(CRUISE · CAUTION · BRAKE · EMERGENCY · HOLD)로 속도를 묶는다
- 모듈 사이는 ROS 2 토픽으로 잇는다. 판단과 제어의 약속은 [찬일2/v5/README.md](찬일2/v5/README.md) '제어(성주)와의 연결'

## 결과 (목표는 팀 계획 발표 10/8)

| 항목 | 목표 | 결과 | |
|---|---|---|---|
| 정류장 정차 오차 | ±1~1.5 m | 앞뒤 −0.40 ~ −0.46 m, 옆 0.032 m 이하 | 달성 |
| 경로 추종 오차 | ±0.2 m | 직선·완만 RMS 0.003~0.087 m, 차로 바꿈 RMS 최대 0.154 m | 달성 |
| 순환 노선 | 정류장 6곳 완주 | 연속 3바퀴 18/18 도착, 충돌 0, 거짓 정지 0 | 달성 |
| 정류장 사이 주행 | 30쌍 | 28쌍 도착 | 일부 |
| 돌발 대응 | 80% 이상 | 움직이는 중 충돌 없음 9/19 = 47% | 미달 |
| 제어 | 시연 문제 재발 없음 | 오프라인 시험 47/47, 경로 40번 바꿔도 계획 꺼짐 0 | 확인 |

지도·인지 값은 11/27 고정 판(규민), 제어 값은 12/16 판. 자세한 근거는 각 폴더 README.

## 실행 (시연 판)

필요한 것: CARLA 0.9.15(`~/carla`), 규민 인계 묶음을 깐 `~/campus_mobility_sim`(설치 순서 [규민/README.md](규민/README.md) '폴더 안내'),
Autoware 1.9.0 도커 이미지, 성주 설정 파일 `~/sj/`([성주/v4_final/README.md](성주/v4_final/README.md)).

```bash
# 1) CARLA + 꾸밈 지도 + Autoware + 판단·안전 감시·버튼 패널 + 교내 차·학생을 한 번에 (3~4분)
VEH_COMPOSE=$HOME/sj/sj_veh_cw_st.override.yaml nohup bash 찬일2/v5/tools/tour_life.sh > ~/tour_life.log 2>&1 &
tail -f ~/tour_life.log        # "교내 생활 켬"이 나오면 준비 끝 → 버튼 패널 http://localhost:8765

# 2) (선택) 앞 카메라 YOLO 창. 안전 감시의 '비켜 가기'는 이 카메라로 맞은편 차로를 확인할 때만 우회한다
~/sj/venv-cam/bin/python 성주/v4_final/tools/cam_yolo.py --res 640x360

# 3) (선택) 사람 없이 시연을 한 바퀴 돌리고 화면 녹화
~/campus_mobility_sim/.venv-carla/bin/python 찬일2/v5/tools/auto_demo.py --keep --scenes 1,2,4,5

# 끄기
pkill -f tools/tour_life.sh
```

- 한 번에 **tour_life.sh 하나만** 띄운다. 두 개가 겹치면 뒤에 뜬 쪽이 앞의 셔틀·차량을 지운다
- 판단·안전 감시 시험(CARLA 없이): `cd 찬일2/v5 && python3 -m pytest -q tests`

## 폴더 안내

| 폴더 | 내용 |
|---|---|
| [docs/final/](docs/final/) | 최종 발표자료, 시연 영상 3편 |
| [규민/](규민/README.md) | 캠퍼스 지도(OSM → OpenDRIVE → Lanelet2), LiDAR 인지, 실행 도구, 인계 묶음 handoff2~4 |
| [찬일2/](찬일2/README.md) | 셔틀 판단 v2~v5. **최종 판은 [찬일2/v5](찬일2/v5/README.md)** (판단 + 안전 감시 통합판 + 버튼 패널 + 시연 도구) |
| [성주/](성주/README.md) | 제어 판 흐름 v1~v3, 최종 설정·도구 [성주/v4_final](성주/v4_final/README.md) |
| `찬일` (파일) | 찬일 v2 초기 설명(11/9). 지금은 [찬일2/README.md](찬일2/README.md)가 최신 |
| `역할` (파일) | 처음 역할 분담 |
| `ansible/`, `docker/`, `repositories/`, `src/` 등 | Autoware 1.9.0 작업 공간 원본. 원래 README는 [docs/autoware/README_autoware.md](docs/autoware/README_autoware.md) |

## 개발 일정

| 날짜 | 한 일 |
|---|---|
| 9/29 | 저장소 · 역할 분담 |
| 10/8 | 계획 발표 (목표·기준) |
| 10/9 ~ 11/4 | 캠퍼스 도로망 CARLA에 띄움 → Autoware로 정류장 30쌍 → LiDAR 인지 · 순환 노선 · 스프린터 |
| 11/7 ~ 11/15 | 제어 노드, 판단 v2(호출) → v3(팀 지도 순환) → v4(버튼 · 하차벨 · 비상정지) |
| 11/12 | 중간발표 |
| 11/21 ~ 11/27 | 판단 v5(판단 분리), 지도 · 인지 고정 판(3바퀴 18/18) |
| 12/9 ~ 12/16 | 시연 묶음 · 꾸밈 지도, 안전 감시 · 속도 정책, CARLA 통합 시험(12/14), 최단 경로 · 비켜 가기 · 시연 녹화 |
| 12/17 | 최종발표 |

## 한계와 다음 할 일

- 돌발 대응 성공률 47%로 목표(80%)에 못 미침. 보행자 첫 검출 거리(8.67 m)가 15 km/h 정지 거리(12.9 m)보다 짧고, 걷는 사람 추적 속도가 0 근처로 나옴(Autoware 추적기 고정값)
- 새 경로를 받을 때 Autoware 계획 컨테이너가 가끔 꺼짐(ROS 2 경합 추정). 단일 스레드로 띄워 줄였지만 근본 수정은 Autoware 코드
- 막힘 풀기·비켜 가기는 시뮬레이션에서만 확인. 실제 차에서는 사람이 지켜봐야 함
- 2대 반대 방향 운행, 길 밖 정차 칸, 교차로 turn_direction 태그는 다음 단계

## 라이선스

이 저장소는 Autoware 작업 공간(Apache License 2.0, [LICENSE](LICENSE), [NOTICE](NOTICE)) 위에 팀 코드를 더했다.
지도 데이터 © OpenStreetMap contributors (ODbL).
