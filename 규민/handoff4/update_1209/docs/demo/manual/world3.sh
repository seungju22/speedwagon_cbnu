#!/bin/bash
# 세션108: docs/demo/manual/world2.sh 사본(그 파일은 그대로). 바꾼 것: v51f(둘러보기 꾸밈 판 = v5.1d + map/data/layers_v51f/layers_v51f_extra.json, v5.1e 몫 포함) 더함
# 세션107: docs/demo/manual/world.sh 사본(그 파일은 그대로). 바꾼 것: v51e(둘러보기 꾸밈 판 = v5.1d + map/data/layers_v51e/layers_v51e_extra.json) 더함
# 세션105b 손 명령 한 장(docs/demo/MANUAL.md A)용: CARLA 가 떠 있을 때 캠퍼스 월드와 레이어를 처음부터 올림. 메뉴를 거치지 않음
# 사용: bash docs/demo/manual/world.sh v50   (주행용, 건물 회색 v5.0)
#       bash docs/demo/manual/world2.sh v51d  (둘러보기용, 길에서 보이는 네 동만 외벽 v5.1d)
#       bash docs/demo/manual/world2.sh v51e  (둘러보기 기본, v5.1d + 소나무 숲·산울타리·잔디·은행나무 121개)
# 하는 일(차례): 도로망 v3.26 월드 -> 바닥·나무 -> 레이어 v4.14 -> v4.17 지면 판 -> 건물(v5.0 또는 v5.1d). 상태 파일은 integration/logs/manual/
# 세션105b 메뉴 setup_world.sh 와 같은 인자(단계 0 = v5.0, v5.1d 단계 1)
set -e
C=~/campus_mobility_sim; cd $C; PY=$C/.venv-carla/bin/python; export OUTD=manual; W=$C/integration/logs/manual; mkdir -p $W
case "$1" in v50) F=map/data/layers_v50/layers_v50.json; LL=bld50; SK=deco_pit,deco_walk;; v51d|v51e|v51f) F=map/data/layers_v51b/layers_v51b.json; SK=deco_pit,deco_walk,deco_gate; LL="bld51_base,r01_B,r02_B,r03_A,r04_A,r05_A,r06_A,r07_B,r08_A,r09_A,r10_A,r11_A,r12_A,r13_A,r14_A,r15_A,r16_A,gate_B";; *) echo "사용: world2.sh v50|v51d|v51e"; exit 2;; esac
rm -f $W/layers_state.json
echo "$(date +%T) 월드 올림(약 15 s)"; $PY map/scripts/load_campus_world.py --xodr map/maps/v326/cbnu_campus_v326.xodr > $W/world.log 2>&1
echo "$(date +%T) 바닥·나무"; $PY map/scripts/place_campus_layers_s66.py --layers ground,trees --repr 나 --seed 49 --ground-mesh Plane --mesh-sizes map/docs/logs/s51_bench/mesh_sizes.json --xodr map/maps/v326/cbnu_campus_v326.xodr --trees-layout map/data/layers_v414/trees_layout_s90f.csv --layout map/data/layers_v417/buildings_layout_v417.csv --layout2 map/data/layers_v417/buildings_layout_tier2_v417.csv --state $W/layers_state.json >> $W/world.log 2>&1
echo "$(date +%T) 레이어 v4.14·v4.17"; $PY docs/handoff/tools/c_layers.py --file map/data/layers_v414/layers_v414.json --tag v414 --skip $SK >> $W/world.log 2>&1
$PY docs/handoff/tools/c_layers.py --file map/data/layers_v417/layers_v417_ground.json --tag v417 >> $W/world.log 2>&1
echo "$(date +%T) 건물 $1"; $PY docs/handoff/tools/c_layers.py --file $F --layers "$LL" --tag bld_$1 >> $W/world.log 2>&1
[ "$1" = v51f ] && { echo "$(date +%T) 둘러보기 꾸밈 v5.1f(957개)"; $PY docs/handoff/tools/c_layers.py --file map/data/layers_v51f/layers_v51f_extra.json --tag ext_v51f >> $W/world.log 2>&1; }
[ "$1" = v51e ] && { echo "$(date +%T) 둘러보기 꾸밈 v5.1e(121개)"; $PY docs/handoff/tools/c_layers.py --file map/data/layers_v51e/layers_v51e_extra.json --tag ext_v51e >> $W/world.log 2>&1; }
echo "$(date +%T) 끝: $(tail -1 $W/world.log | cut -c1-100)"
