#!/usr/bin/env python3
"""세션104 1: 98 에서 OSM 이름으로 못 맞춘 네 건물을 '자리'로 다시 맞춤 -> 외벽 근거표 v5.1c
규칙(세션104 지시): 사진 간판이 있는 건물이고, 그 자리에 OSM building 다각형이 하나로 정해지면 그 다각형에 외벽.
  하나로 안 정해지면 A 그대로. 건물 모양·자리는 OSM 다각형 그대로(사진은 겉모양만)
자리 근거: campus_v2 사진에 GPS(EXIF) 없음(76장 모두, 세션104 확인) -> 사진 속 이웃 간판 건물과 OSM 다각형 거리로만 좁힘
후보: 원본 OSM(map/data/raw/cbnu_campus.osm) building way 전부. v5.0 에 상자가 있는지(census_s97 경계 안)도 적음
출력 map/data/layers_v51c/evidence_v51c.csv(v5.1 근거표 + 네 줄 다시 맞춘 결과), candidates_v51c.json, v51c_changes.json
레이어 json 은 바뀐 것이 없으면 만들지 않음(v5.1b 그대로 씀)
데이터 (c) OpenStreetMap contributors, ODbL 1.0
사용: .venv-carla/bin/python map/scripts/s104_rematch_v51c.py"""
import csv, hashlib, json, sys, xml.etree.ElementTree as ET
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import s72_common as K
from shapely.geometry import Polygon

C = K.BASE.parent; OUT = K.BASE / "data/layers_v51c"; OUT.mkdir(parents=True, exist_ok=True)
SRC = {"raw_osm": K.BASE / "data/raw/cbnu_campus.osm", "census": K.BASE / "data/layers_v50/census_s97.csv",
       "evidence_v51": K.BASE / "data/layers_v51/evidence_v51.csv", "layers_v51b": K.BASE / "data/layers_v51b/layers_v51b.json"}
def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()
cen = {r["way_id"]: r for r in csv.DictReader(open(SRC["census"]))}
T = ET.parse(SRC["raw_osm"]).getroot()
B = {}
for w in T.iter("way"):
    t = {x.get("k"): x.get("v") for x in w.iter("tag")}
    if "building" in t and w.get("id") in K.WAYS:
        B[w.get("id")] = (t, Polygon([K.osm_xy(i) for i in K.WAYS[w.get("id")][0]]).buffer(0))
def info(w):
    t, P = B[w]; return dict(way=w, name=t.get("name", ""), levels=t.get("building:levels", ""), building=t.get("building", ""),
                             cx=round(P.centroid.x, 1), cy=round(P.centroid.y, 1), in_v50=w in cen and cen[w]["inside"] == "True")
def near(w0, d):   # 간판 건물 w0 에서 d m 안 building
    P0 = B[w0][1]; return [info(w) for w, (t, P) in B.items() if w != w0 and P.distance(P0) <= d]
res = []
# 1 고층 기숙사(사진 48·64, 번호 안 읽힘). 46·49·69 에서 E8-4·E8-6·E8-8 뒤에 보임 -> E8-8(471400839) 40m 안 14층 건물
dorm = [x for x in near("471400839", 40.0) if x["levels"] and int(x["levels"]) >= 10]
res.append(dict(bld="E8-11 등 고층 기숙사", photos="48,64 (이웃 46,49,69)", how="E8-8 40m 안 10층 이상 building", cands=dorm,
                decision="A" if len(dorm) != 1 else "B", why=f"후보 {len(dorm)}개(같은 14층), 사진 48·64 에 자리 정보 없어 하나로 못 정함"))
# 2 양진재(사진 60 표석). 표석 뒤 5~6층 벽돌 건물. 이웃 사진 59(스포츠센터 앞 길)·61(E7-3). 두 간판 건물 사이 200m 안 이름 없는 building
sp, e73 = "452421702", "452601510"
mid = [x for x in near(sp, 200.0) if B[x["way"]][1].distance(B[e73][1]) <= 200.0 and not x["name"]]
res.append(dict(bld="양진재", photos="60 (이웃 59,61)", how="스포츠센터·E7-3 둘 다 200m 안 이름 없는 building", cands=mid,
                decision="A", why=f"후보 {len(mid)}개. 1개라도 A: 사진 속 표석 뒤 건물은 5~6층 긴 벽돌 건물인데 후보는 바닥 214m2·층 태그 없음(크기 안 맞음). 200m 는 내가 정한 값이라 자리 근거가 약함. 표석은 주차장 입구 돌이고 건물 벽 간판이 아님(판단, 보수)"))
# 3 충북대학교병원(사진 71 간판). OSM 이름 '충북대학교 병원' 하나(띄어쓰기만 다름)
hos = [info(w) for w, (t, P) in B.items() if t.get("name", "").replace(" ", "") == "충북대학교병원"]
res.append(dict(bld="충북대학교병원", photos="71", how="OSM 이름 띄어쓰기 빼고 같은 것", cands=hos,
                decision="A", why=f"후보 {len(hos)}개로 정해지나 OSM 캠퍼스 경계(relation 6705106) 밖이라 v5.0 에 상자 없음. 경계 밖 건물을 새로 놓는 것은 이번 범위 밖으로 봄(판단, 사용자 결정 항목)"))
# 4 제2학생회관: 간판 사진 번호 없음(98) -> 규칙 첫 조건(사진 간판) 못 채움
st = [info(w) for w, (t, P) in B.items() if "학생회관" in t.get("name", "")]
res.append(dict(bld="제2학생회관", photos="-", how="이름에 '학생회관' 든 building(참고)", cands=st, decision="A", why="간판 사진 없음(98 대조). 규칙 첫 조건 못 채움"))
json.dump(res, open(OUT / "candidates_v51c.json", "w"), ensure_ascii=False, indent=1)
note = {"양진재": 1, "충북대학교병원": 2, "E8-11 등 고층 기숙사": 0, "제2학생회관": 3}
rows = list(csv.DictReader(open(SRC["evidence_v51"])))
for r in rows:
    for x in res:
        if r["건물"] == x["bld"]:
            r["근거"] = "근거 없음 -> A(세션104 자리 다시 맞춤: 하나로 안 정해짐)" if x["decision"] == "A" else "사진 간판 + 자리 일치, OSM 이름 없음"
            r["메모"] = (r["메모"] + " / s104: " + x["why"] + " 후보 " + ";".join(f"{c['way']}({c['name'] or '이름 없음'},{c['levels']}층)" for c in x["cands"])).strip(" /")
with open(OUT / "evidence_v51c.csv", "w", newline="") as f:
    wr = csv.DictWriter(f, fieldnames=list(rows[0].keys())); wr.writeheader(); wr.writerows(rows)
nb = sum(1 for x in res if x["decision"] == "B")
ch = dict(session="s104", src={str(k): sha(v) for k, v in SRC.items()},
          changes=[f"{x['bld']}: {x['decision']} ({x['why']})" for x in res],
          layers="바뀐 건물 0 -> 레이어 json 새로 안 만듦. 둘러보기 외벽 레이어는 v5.1b(layers_v51b.json) 그대로" if nb == 0 else f"B 로 바뀐 건물 {nb}",
          out={p.name: sha(p) for p in [OUT / "evidence_v51c.csv", OUT / "candidates_v51c.json"]})
json.dump(ch, open(OUT / "v51c_changes.json", "w"), ensure_ascii=False, indent=1)
for x in res: print(x["bld"], x["decision"], len(x["cands"]), ";".join(f"{c['way']}:{c['name'] or '-'}:{c['levels']}:{c['in_v50']}" for c in x["cands"])[:300])
print("B", nb)
