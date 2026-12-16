# 수정판 td2: 교차로 turn_direction(left/right만)

동결 판 Lanelet2 v3.3zb에 교차로 방향 태그만 더한 수정판. 팀 시연·통합에는 안 씀. 시연·통합은 동결 판 그대로.

## 바꾼 것

- 변환 도구가 만든 교차로 레인렛 457개 중 left 149개, right 134개에 turn_direction 태그를 붙임
- 형상(점·경계·가운데 선)과 다른 태그는 그대로. 도로망 xodr v3.26도 그대로
- 해시는 sha256.txt(td2, 동결 v3.3zb, xodr v3.26)

## straight를 뺀 까닭

- 사양(Autoware 지도 요구 사양 vm-03-02)은 교차로 안 레인렛에 straight·left·right를 다 붙이라고 함. 처음 만든 판 td는 사양대로 457개에 다 붙임
- td로 순환 한 바퀴를 돌리니 양성재 → 후문 구간에서 straight를 단 직진 연결 52025 앞에 427 s 서서 6구간 중 5만 도착. 정지 이유 기록이 없어 어느 모듈이 세웠는지는 확정 못 함
- 깜빡이는 left·right만 쓰므로 straight를 빼고 td2를 만듦. 사양과는 다른 판임

## 확인한 것(12/16, CARLA)

- 좌회전 쌍(정문 안쪽 → 양성재) 1회: 120 s 도착, 좌회전 앞 깜빡이 켜짐, 턱 0, 경로 이탈 0
- 순환 1바퀴: 6/6 도착(1,018 s), 52025를 막힘 없이 지남, 새 정지 0, 턱 자리는 동결 판 기록과 같음, 계획 컨테이너 죽음 0
- 상세는 ../../README.md '⑥ 재현 결과', 회차 요약 ../../logs/runs_1216.md

## 안 한 것

- 30쌍 전체 주행
- 순환 여러 바퀴(한 바퀴뿐이라 되풀이 확인 안 됨)
- straight 연결에서 왜 섰는지(정지 모듈 이름) 확정

## 쓰는 법

동결 판 lanelet2_map.osm 대신 이 폴더의 lanelet2_map.osm을 Autoware 지도 폴더(OpenDriveMap)에 넣음. 지도 폴더 이름은 CARLA 맵 이름(OpenDriveMap)과 같아야 함. xodr는 동결 판 v3.26 그대로 씀.

s118_td2_map.override.yaml은 그 지도 폴더를 컨테이너에 붙이는 설정 사본. 경로는 ~/campus_mobility_sim 기준이라 자기 자리에 맞게 바꿔 씀. 첫 주석 줄만 원본과 다름.
