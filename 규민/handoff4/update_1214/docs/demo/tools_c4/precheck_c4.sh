#!/bin/bash
# 12/14 c4: tools_c2/precheck_c3.sh 사본(그대로 둠). 바꾼 것(c4: 주석): AC 0 을 BAD 로 안 봄(배터리 %·전원 모드만 적음), c4 파일 확인, 꾸밈 고정 12/9 67 확인, 결과 precheck_c4.txt
# 12/7 c3: tools_c2/precheck_c2.sh 사본(c2 판 그대로). 바꾼 것: 결과 파일 precheck_c3.txt, 필요한 파일에 c3 메뉴·v5.1f 두 파일 더함, v5.1f 해시 줄 더함(c3: 주석) 필요한 파일 목록 끝 세 개(c3 메뉴·v5.1f 두 파일)가 c3 몫
# 12/6 c2: docs/demo/tools_c/precheck_c.sh 사본. 주석 아닌 줄의 tools_c -> tools_c2, _c.sh -> _c2.sh. 그 밖에 바꾼 것은 이 줄 밑 "c2:" 주석
# 12/5: docs/demo/tools_b/precheck_b.sh 사본. 바꾼 것: 도구 목록을 tools_c·demo_menu_c.sh·s106 회차 스크립트로(로그 폴더 사본 없음), 보호 해시 스크립트 뺌(세션 일)
# 회차 시작 전 확인(CARLA 앞): 레이어 상태 파일·world_mark·멈춤 표시 지움, 필요한 파일, 동결 해시 33·10, 판 이름, AC. 못 넘은 줄 BAD. 결과 $L/precheck.txt
source ~/campus_mobility_sim/docs/demo/tools_c4/common_c4.sh; F=$L/precheck_c4.txt; bad=0; cd $C
{ echo "time $(date '+%F %T')"
  ls $S/layers_state_*.json 2>/dev/null && { rm -f $S/layers_state_*.json; echo "레이어 상태 파일 지움"; } || echo "레이어 상태 파일 없음(지울 것 없음)"
  rm -f $S/world_mark $S/SELFSTOP $S/MEMSTOP $S/DOWN_DONE $S/DEADLINE_STOP $S/STARTFAIL; echo "world_mark·멈춤 표시 지움"
  for f in integration/config/s91b_demo_live.env integration/config/s96c_v33zb_map.override.yaml map/maps/v326/cbnu_campus_v326.xodr \
    integration/maps/s96c_v33zb/OpenDriveMap/lanelet2_map.osm integration/maps/s96c_v33zb/OpenDriveMap/map_projector_info.yaml \
    integration/config/s90e_sprinter_brmap.override.yaml map/data/shuttle_platforms_v33k_r1_sprinter.yaml map/data/routes/circulation_v33k_r1_sprinter.yaml \
    integration/config/s90e_onroad_v411.json perception/config/s93b_facility_polygons_v414.json perception/config/s97_building_rects_v50.json perception/tools/s97_fac_swap.sh \
    integration/docs/tools/s106_run_loop_scn.sh integration/docs/tools/i5_cleanup.py integration/docs/tools/s100_power_watch.sh integration/docs/tools/s100_power_mark.py integration/docs/tools/s98_alive_watch.sh integration/docs/tools/s58_monitor.sh integration/docs/tools/s85_draw_lines.py integration/docs/tools/s89_chase_cam.py integration/docs/tools/s104_tour.py integration/docs/tools/s80_run_summary.py integration/docs/tools/s92_stop_summary.py \
    map/data/center_lines/center_lines_v33t_all.json map/scripts/load_campus_world.py map/scripts/place_campus_layers_s66.py map/data/layers_v414/trees_layout_s90f.csv \
    map/data/layers_v414/layers_v414.json map/data/layers_v417/layers_v417_ground.json map/data/layers_v50/layers_v50.json map/data/layers_v51b/steps_v51b.csv map/data/layers_v51b/layers_v51b.json map/data/layers_v51d/steps_v51d.csv \
    map/docs/logs/s51_bench/mesh_sizes.json perception/scenarios/scenarios_v5.json perception/scenarios/scn_batch_s97.py perception/scenarios/scn_run_s97.py docs/handoff/tools/c_layers.py \
    docs/demo/demo_menu_c2.sh integration/docs/tools/s104_tour.py map/data/layers_v51e/layers_v51e_extra.json map/data/layers_v51e/steps_v51e.csv docs/demo/demo_menu_c3.sh map/data/layers_v51f/layers_v51f_extra.json map/data/layers_v51f/steps_v51f.csv; do [ -f "$f" ] && echo "있음 $f" || { echo "BAD 없음 $f"; bad=1; }; done
  for f in common.sh up_c2.sh down_c2.sh setup_world_c2.sh run_scn_c2.sh memguard_c2.sh deadline_guard_c2.sh memrec_c2.sh wwatch.py s91cc.py demo_item_c2.sh demo_prep_c2.sh demo_down_c2.sh demo_aw_down_c2.sh demo_result.py demo_xkey.py guards_c2.sh chase_cam_c2.py \
    plans/segs_L1.txt plans/segs_2.txt plans/segs_3.txt plans/segs_4.txt plans/c_b2.txt plans/c1.txt plans/b6.txt; do
    [ -f "$D/$f" ] && echo "있음 tools_c2/$f" || { echo "BAD 없음 tools_c2/$f"; bad=1; }; done
  n=$(sha256sum -c map/maps/frozen_1127.sha256 2>/dev/null | grep -c ': OK'); echo "동결 11/27 $n/33 OK"; [ $n = 33 ] || { bad=1; echo "BAD 동결 11/27"; }
  n=$(sha256sum -c map/maps/frozen_v31.sha256 2>/dev/null | grep -c ': OK'); echo "동결 v3.1 $n/10 OK"; [ $n = 10 ] || { bad=1; echo "BAD 동결 v3.1"; }
  for h in edb3b42b 4f35823f 63af8e0e 0ce2c304 779fda53; do c=$(grep -c "^$h" map/maps/frozen_1127.sha256); echo "판 해시 $h 동결 목록 $c"; [ $c -ge 1 ] || { bad=1; echo "BAD 판 해시 $h"; }; done
  echo "판 이름 도로망 v3.26 edb3b42b · Lanelet2 v3.3zb 4f35823f · 정류장 v4 63af8e0e · 30쌍 v4.1 0ce2c304 · 레이어 v4.17 + 건물 v5.0 779fda53"
  e=$(sha256sum map/data/layers_v51e/layers_v51e_extra.json | cut -c1-8); echo "둘러보기 판 v5.1e 더한 꾸밈 $e(기록 a7aed0d8, 12/6)"; [ "$e" = a7aed0d8 ] || { bad=1; echo "BAD v5.1e 해시"; }   # c2
  e=$(sha256sum map/data/layers_v51f/layers_v51f_extra.json | cut -c1-8); echo "둘러보기 판 v5.1f 더한 꾸밈 $e(기록 c17eb21b, 12/7)"; [ "$e" = c17eb21b ] || { bad=1; echo "BAD v5.1f 해시"; }   # c3
  ac=$(cat /sys/class/power_supply/ADP1/online); echo "AC $ac 배터리 $(cat /sys/class/power_supply/BAT0/capacity)% 전원 모드 $(timeout 3 powerprofilesctl get)"; [ "$ac" = 1 ] || echo "알림 AC $ac: 배터리로 진행(c4, 12/13 결정)"   # c4: BAD 아님
  for f in docs/demo/demo_menu_c4.sh docs/demo/tools_c4/common_c4.sh docs/demo/tools_c4/explore_c4.py docs/demo/tools_c4/run_scn_c4.sh docs/demo/tools_c4/demo_item_c4.sh docs/demo/tools_c4/demo_prep_c4.sh integration/docs/tools/s112_run_loop_scn.sh integration/config/s90e_seg_L.txt map/data/routes/circulation_v33k_r1_sprinter.yaml map/data/shuttle_platforms_v33k_r1_sprinter.yaml; do [ -f "$f" ] && echo "있음 $f" || { echo "BAD 없음 $f"; bad=1; }; done   # c4
  n=$(sha256sum -c map/maps/frozen_1209.sha256 2>/dev/null | grep -c ': OK'); echo "꾸밈 고정 12/9 $n/67 OK"; [ $n = 67 ] || { bad=1; echo "BAD 꾸밈 고정 12/9"; }   # c4
  echo "precheck ok $((1-bad))"; } > $F 2>&1
cat $F; [ $bad = 0 ]
