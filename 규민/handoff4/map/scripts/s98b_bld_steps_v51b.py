#!/usr/bin/env python3
"""세션98b 0b: 레이어 v5.1b(한 동씩 켜고 끌 수 있는 판).

원본(바이트 그대로 둠)
  map/data/layers_v51/layers_v51.json      (패널 4 m, 세션98)
  map/data/layers_v51/p8/layers_v51.json   (패널 8 m = 두 층 한 장, 세션98 대비 판)
만드는 것
  map/data/layers_v51b/layers_v51b.json  : v51 그대로 + N2 의 B 패널만 p8 것(8 m)으로 바꿈. 층 이름은 v51 과 같음(rNN_A / rNN_B)
  map/data/layers_v51b/steps_v51b.csv    : 단계별로 올릴 층·끌 v4.14 층·actor 수
  map/data/layers_v51b/v51b_changes.json : 원본 sha256·바꾼 것
단계(사용자 결정 2, 세션98b): 0 = v5.0(모두 A), 1 = v5.1a(N13 B), 2 = v5.1b(+ N2 8 m 패널, 정문 gate_B 같이), 3.. = 순위(rank_v51.csv)대로 한 동씩
사용: python3 map/scripts/s98b_bld_steps_v51b.py
"""
import csv, hashlib, json, os

C = os.path.expanduser('~/campus_mobility_sim')
SRC4 = f'{C}/map/data/layers_v51/layers_v51.json'
SRC8 = f'{C}/map/data/layers_v51/p8/layers_v51.json'
RANK4 = f'{C}/map/data/layers_v51/rank_v51.csv'
RANK8 = f'{C}/map/data/layers_v51/p8/rank_v51.csv'
OUT = f'{C}/map/data/layers_v51b'


def sha(p):
    return hashlib.sha256(open(p, 'rb').read()).hexdigest()


def main():
    d4 = json.load(open(SRC4)); d8 = json.load(open(SRC8))
    r4 = list(csv.DictReader(open(RANK4))); r8 = list(csv.DictReader(open(RANK8)))
    n2_4 = [r for r in r4 if r['number'] == 'N2'][0]; n2_8 = [r for r in r8 if r['number'] == 'N2'][0]
    k4 = 'r%02d' % int(n2_4['rank']); k8 = 'r%02d' % int(n2_8['rank'])
    a4 = [a for a in d4['actors'] if a['layer'] == k4 + '_A']
    a8 = [a for a in d8['actors'] if a['layer'] == k8 + '_A']
    strip = lambda L: sorted(json.dumps({k: v for k, v in a.items() if k != 'layer'}, sort_keys=True) for a in L)
    assert strip(a4) == strip(a8), 'N2 A 상자가 두 판에서 다름'
    b8 = []
    for a in d8['actors']:
        if a['layer'] == k8 + '_B':
            b = dict(a); b['layer'] = k4 + '_B'; b8.append(b)
    actors = [a for a in d4['actors'] if a['layer'] != k4 + '_B']
    # 순서: 원래 자리에 끼움(층 이름만으로 고르므로 순서는 상관없으나 보기 좋게)
    i = next(j for j, a in enumerate(d4['actors']) if a['layer'] == k4 + '_B')
    actors = actors[:i] + b8 + actors[i:]
    os.makedirs(OUT, exist_ok=True)
    out = {'note': '세션98b 레이어 v5.1b: v5.1(패널 4 m) 에서 N2(%s) B 패널만 p8(8 m, 두 층 한 장) 것으로 바꿈. 층 이름 v5.1 과 같음. 만든 것 map/scripts/s98b_bld_steps_v51b.py. 지도 좌표. 데이터 (c) OpenStreetMap contributors, ODbL 1.0' % k4,
           'pscale': d4.get('pscale'), 'src': {'layers_v51': sha(SRC4)[:16], 'layers_v51_p8': sha(SRC8)[:16]}, 'actors': actors}
    fj = f'{OUT}/layers_v51b.json'
    json.dump(out, open(fj, 'w'), ensure_ascii=False, indent=0)
    cnt = {}
    for a in actors:
        cnt[a['layer']] = cnt.get(a['layer'], 0) + 1
    # 단계 목록
    rows = []; ranks = sorted(int(r["rank"]) for r in r4 if int(r["rank"]) > 0)
    allA = ['bld51_base'] + ['r%02d_A' % k for k in ranks]
    tot0 = sum(cnt[x] for x in allA)
    rows.append({'step': 0, 'name': 'v5.0(0동)', 'add_building': '-', 'load_file': 'map/data/layers_v50/layers_v50.json', 'load_layers': 'bld50',
                 'skip_v414': 'deco_pit,deco_walk', 'added_B': 0, 'removed_A': 0, 'bld_actors': tot0})
    on = []
    for k in ranks:
        r = [x for x in r4 if int(x['rank']) == k][0]
        on.append(k)
        lay = ['bld51_base'] + ['r%02d_B' % j for j in on] + ['r%02d_A' % j for j in ranks if j not in on]
        gate = 2 in on  # 정문 gate_B 는 N2 단계부터(정문 = 문주 + N2 랜드마크)
        if gate:
            lay.append('gate_B')
        tot = sum(cnt[x] for x in lay)
        rows.append({'step': len(on), 'name': {1: 'v5.1a', 2: 'v5.1b'}.get(len(on), 'v5.1b+%d' % (len(on) - 2)),
                     'add_building': '%s %s' % (r['number'], r['name']) + (' (8 m 패널)' if r['number'] == 'N2' else '') + (' + 정문 gate_B' if r['number'] == 'N2' else ''),
                     'load_file': 'map/data/layers_v51b/layers_v51b.json', 'load_layers': ','.join(lay),
                     'skip_v414': 'deco_pit,deco_walk' + (',deco_gate' if gate else ''),
                     'added_B': cnt['r%02d_B' % k] + (cnt['gate_B'] if r['number'] == 'N2' else 0), 'removed_A': cnt['r%02d_A' % k], 'bld_actors': tot})
    fs = f'{OUT}/steps_v51b.csv'
    with open(fs, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    ch = {'session': 's98b', 'src': {SRC4.replace(C + '/', ''): sha(SRC4), SRC8.replace(C + '/', ''): sha(SRC8)},
          'changes': ['N2(%s) B 패널 %d 장(4 m) -> p8 %s_B %d 장(8 m). N2 A 상자 %d 개는 두 판이 같음(확인)' % (k4, len([a for a in d4['actors'] if a['layer'] == k4 + '_B']), k8, len(b8), len(a4))],
          'by_layer': cnt, 'out': {fj.replace(C + '/', ''): sha(fj), fs.replace(C + '/', ''): sha(fs)},
          'check': 'N2 8 m 패널은 p8 검사(layers_v51/p8/layers_v51_check.json viol_lane05 0, viol_drive03 0) 그대로. 다른 층은 v5.1 검사 그대로'}
    json.dump(ch, open(f'{OUT}/v51b_changes.json', 'w'), ensure_ascii=False, indent=1)
    for r in rows:
        print(r['step'], r['name'], r['add_building'], r['added_B'], r['bld_actors'])


if __name__ == '__main__':
    main()
