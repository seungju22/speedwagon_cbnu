# 세션107 c2: docs/demo/tools_c/common.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh
# 세션106 시연 묶음 c 공통 자리. 도구는 모두 이 폴더(docs/demo/tools_c) 것만 부름. 기록 폴더 이름 하나만 DEMO_OUTD 로 고름(기본 s106)
# C 저장소, D 이 폴더, L 기록(integration/logs/$DEMO_OUTD), S CARLA 상태, O 메뉴 기록, G 출발 문, PY CARLA 파이썬
C=~/campus_mobility_sim; D=$C/docs/demo/tools_c2; DEMO_OUTD=${DEMO_OUTD:-s107}; L=$C/integration/logs/$DEMO_OUTD; S=$L/carla; O=$L/demo; G=$L/gate
PY=$C/.venv-carla/bin/python; T=$C/integration/docs/tools; mkdir -p $S $O $G
