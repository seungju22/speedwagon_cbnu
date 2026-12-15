# update_1209

전체 요약은 규민/README.md.

handoff4 첫 묶음(11/28) 뒤에 바뀐 것과 새로 만든 것을 모음. handoff4의 기존 파일은 덮지 않음.

- 시연: 12/9 발표용 메뉴는 docs/demo/demo_menu_c3.sh(c3). demo_menu_c2.sh(c2)는 그 앞 판. 12/14 배터리 판 c4는 update_1214에 있음
  - docs/demo/README.md는 시연 순서와 시간, docs/demo/MANUAL.md는 메뉴 없이 손으로 치는 명령
  - 메뉴가 부르는 도구는 docs/demo/tools_c2/, docs/demo/manual/
- 둘러보기 꾸밈 레이어: 시연에서 캠퍼스를 둘러볼 때만 올리는 나무·산울타리·잔디 판 등
  - 기본 map/data/layers_v51f/(꾸밈 물체 957개), 화면이 끊기면 쓰는 대체 map/data/layers_v51e/(121개)
  - 만든 스크립트 map/scripts/s107_make_v51e.py·s108_make_v51f.py
- 주행 도구: 순환·시나리오 회차 실행 스크립트는 integration/docs/tools/s106_run_loop_scn.sh가 이 묶음의 마지막 판. s104·s105b는 앞 판
  - 정해진 둘러보기 길은 s104_tour.py
- 문서: docs/map_done_criteria.md(완성 기준표), docs/handoff/README.md, docs/perception_scenarios.md, docs/handoff_planning.md(계획 쪽에 넘기는 것)
  - handoff/README.md·perception_scenarios.md·handoff_planning.md는 12/9 새 판. handoff4/docs/ 아래 같은 이름 파일은 11/28 첫 묶음 그대로 둠
- 고정 목록: docs/handoff/frozen_list_1209.tsv
  - 올린 .md는 문장을 다듬어 목록의 sha256과 다름. 파일마다 몇 줄 다른지는 docs/handoff/upload_note_1209.txt
- v5.1e·v5.1f를 다시 만들려면 저장소에 없는 로컬 입력(현장 사진 목록표, OSM 추출)이 필요함. 결과 json은 이 묶음에 있음
- 현장 사진·영상·bag·로그는 넣지 않음
