#!/bin/bash
# 세션107 c2: docs/demo/tools_c/setup_world_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 세션106: logs/s105b/carla/setup_world.sh 사본(도구 자리 tools_c). 바꾼 것: c_layers.py 는 저장소 docs/handoff/tools 것(OUTD=<기록>/carla 로 상태 파일 자리), 기록 $S
# 같은 CARLA 에서 월드·레이어를 처음부터 다시: 월드 v3.26 -> 바닥·나무 -> v4.14(skip 은 단계표) -> v4.17 지면 판 -> 건물(단계 0 = v5.0, v5.1d 는 STEPS=map/data/layers_v51d/steps_v51d.csv 단계 1)
# 사용: setup_world_c.sh <단계 번호> <설명>. 명령 원문을 $S/runs.txt 에
source ~/campus_mobility_sim/docs/demo/tools_c2/common.sh; cd $C; K=$1; export OUTD=$DEMO_OUTD/carla; CL=$C/docs/handoff/tools/c_layers.py
row=$(python3 -c "import csv;r=[x for x in csv.DictReader(open('${STEPS:-map/data/layers_v51b/steps_v51b.csv}')) if x['step']=='$K'][0];print(r['load_file'],r['load_layers'],r['skip_v414'],r['name'],r['bld_actors'])")
read LF LL SK NM NB <<< "$row"
r() { echo "$(date +%T) [$K $NM] $*" >> $S/runs.txt; "$@" >> $S/setup_$K.log 2>&1 || { echo "$(date +%T) FAIL $*" >> $S/runs.txt; exit 1; }; }
rm -f $S/layers_state_v2nobus_v326s98.json   # 지난 단계 상태 파일(이 묶음이 만든 것)이 있으면 배치 스크립트가 멈춤
touch $S/world_mark   # 월드를 새로 올린 시각. 회차 시작 전 확인이 레이어 상태 파일이 이보다 새것인지 봄
echo "$(date +%T) setup_world 단계 $K ($NM, 건물 actor $NB): $2" >> $S/runs.txt
r $PY ./map/scripts/load_campus_world.py --xodr map/maps/v326/cbnu_campus_v326.xodr
r $PY map/scripts/place_campus_layers_s66.py --layers ground,trees --repr 나 --seed 49 --ground-mesh Plane --mesh-sizes map/docs/logs/s51_bench/mesh_sizes.json --xodr map/maps/v326/cbnu_campus_v326.xodr --trees-layout map/data/layers_v414/trees_layout_s90f.csv --layout map/data/layers_v417/buildings_layout_v417.csv --layout2 map/data/layers_v417/buildings_layout_tier2_v417.csv --state $S/layers_state_v2nobus_v326s98.json
r $PY $CL --file map/data/layers_v414/layers_v414.json --tag v414_$K --skip $SK
r $PY $CL --file map/data/layers_v417/layers_v417_ground.json --tag v417_$K
r $PY $CL --file $LF --layers $LL --tag bld_$K
# c2: 둘러보기 판 v5.1e = v5.1d(STEPS 단계) + 더한 꾸밈(EXTRA=map/data/layers_v51e/layers_v51e_extra.json). EXTRA_DMAX 를 주면 길에서 그 m 넘는 더한 물체를 뺀 사본($S)을 올림(steps_v51e.csv 단계 2~4)
if [ -n "$EXTRA" ]; then EF=$EXTRA
  if [ -n "$EXTRA_DMAX" ]; then EF=$S/extra_dmax${EXTRA_DMAX}.json; python3 -c "import json,sys;d=json.load(open(sys.argv[1]));d['actors']=[a for a in d['actors'] if a['d_path']<=float(sys.argv[2])];d['note']+=' | 길 '+sys.argv[2]+' m 안만(세션107 c2 사본)';json.dump(d,open(sys.argv[3],'w'),ensure_ascii=False)" $EXTRA $EXTRA_DMAX $EF; fi
  echo "$(date +%T) [$K] 더한 꾸밈 $EF($(python3 -c "import json,sys;print(len(json.load(open(sys.argv[1]))['actors']))" $EF)개)" >> $S/runs.txt
  r $PY $CL --file $EF --tag ext_$K
fi
echo "$(date +%T) setup_world 단계 $K 끝: $(tail -1 $S/setup_$K.log | cut -c1-300)" >> $S/runs.txt
