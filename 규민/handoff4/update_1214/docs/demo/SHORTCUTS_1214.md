# 시연 단축 명령 바뀐 것(12/14)

SHORTCUTS.md(12/11 판)는 그대로 두고 바뀐 것만 적음.
단축 명령(~/.local/bin의 cbnu-…)과 아이콘(.desktop)은 이 노트북 전용이라 올리지 않음. 명령 파일은 이 노트북의 docs/demo/shortcuts_c4/에 있고, ~/.local/bin/ 의 같은 이름 연결만 새 파일로 돌림.
다른 컴퓨터에서는 메뉴를 직접 부름(README.md 실행 순서).

## 명령
cbnu-drive        새 명령. 캠퍼스 직접 돌아다니기(방향키 운전·걷기·하늘)
- CARLA가 없으면: 화면 없는 CARLA -> 감시·전원 기록 -> 월드 v5.1f -> 바로 돌아다니기 창. 메뉴 c4를 '0 -> 7'로 부름
- CARLA가 있으면: 월드는 그대로 두고 돌아다니기 창만
- cbnu-drive test면 60 s 자가 시험. 다른 인자는 도구로(예 cbnu-drive --res 960x540 --scale 1.333)
- 끝나도 CARLA는 그대로 둠. 다시 = cbnu-drive, 다 끄기 = cbnu-off
cbnu-demo         메뉴 c4를 띄움(배터리로 돎, ⑦ 직접 돌아다니기, 기본 차례 ① -> ⑦)
cbnu-demo c3      지난 메뉴 c3(그대로)
cbnu-off          더한 것: 메뉴 c4, cbnu-drive가 띄운 메뉴·창, ⑦ 창, 전원 기록. 모두 적어 둔 PID로
cbnu-check        더한 줄: 배터리 %·충전 상태·W, AC, 전원 모드, 메뉴 c4, 돌아다니기, 전원 기록
cbnu              목록에 cbnu-drive·cbnu-demo c3 더함
cbnu-map, cbnu-tour, cbnu-win  그대로

## 아이콘
캠퍼스 돌아다니기 = cbnu-drive(새로 더함, 바탕화면과 프로그램 목록)
캠퍼스 맵·캠퍼스 둘러보기·다 끄기 = 그대로
처음 누를 때 '신뢰하지 않는 실행기' 물음이 나오면 '실행 허용'.

## 주의
- cbnu-map은 그대로라 AC 0이면 멈춤. 배터리로 할 때는 cbnu-drive나 cbnu-demo
- CARLA는 한 부팅에 한 번(SHORTCUTS.md 주의 그대로). cbnu-drive·cbnu-demo는 같은 화면 없는 CARLA를 같이 씀
- 돌아다니기 창은 Autoware가 떠 있거나 다른 틱이 돌면 '경고: … 띄우지 않음'만 내고 안 뜸. ①이 끝나 Autoware가 내려간 뒤 다시
