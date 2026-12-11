# update_1209

handoff4 첫 묶음(11/28) 뒤에 바뀐 것과 새로 만든 것을 모음. handoff4의 기존 파일은 덮지 않음.

- 시연: docs/demo/README.md(시연 순서·시간), docs/demo/MANUAL.md(손 명령), docs/demo/demo_menu_c3.sh(기본 메뉴), demo_menu_c2.sh, docs/demo/tools_c2/, docs/demo/manual/
- 둘러보기 꾸밈 레이어: map/data/layers_v51f/(기본, 957개), map/data/layers_v51e/(대체, 121개), 만든 스크립트 map/scripts/s107_make_v51e.py·s108_make_v51f.py
- 주행 도구: integration/docs/tools/s104·s105b·s106 실행 스크립트, s104_tour.py(둘러보기 길)
- 문서: docs/map_done_criteria.md, docs/handoff/README.md, docs/perception_scenarios.md, docs/handoff_planning.md(계획 쪽에 넘기는 것. 둘 다 새 판이고 handoff4/docs의 것은 첫 묶음 그대로)
- 고정 목록: docs/handoff/frozen_list_1209.tsv. README·MANUAL 등 .md는 올림용으로 낱말만 고친 사본이라 목록의 sha256과 다름. 어느 파일이 몇 줄 다른지는 docs/handoff/upload_note_1209.txt
- v5.1e·v5.1f를 다시 만들려면 로컬 입력(사진 목록표·OSM 추출)이 필요함. s107_make_v51e.py·s108_make_v51f.py가 이 묶음 밖의 로컬 기록 폴더를 읽음. 결과 json은 이 묶음에 있음
- 현장 사진·영상·bag·로그는 넣지 않음
