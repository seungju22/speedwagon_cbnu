#!/usr/bin/env python3
"""세션100: 구간마다 전원 표시. 회차 로그(i5_run_<tag>.log)의 'seg <이름> start' / 'seg <이름> end' 시각과 전원 기록을 맞춰
구간별로 AC·배터리·프로필을 적음. 표시: AC(내내 AC) / 배터리(한 틱이라도 AC 0) / 배터리·절전(power-saver 가 한 틱이라도)
전원 기록 둘 중 하나:
  --csv  s100_power_watch.sh 의 csv(time,epoch,ac,bat_pct,bat_status,profile)
  --upower /var/lib/upower/history-charge-*.dat(epoch 값 상태). discharging = 배터리. 프로필은 없어서 --saver-below % 로 미룸
     (GNOME power-saver-profile-on-low-battery 가 켜져 있으면 20% 밑에서 power-saver). 지난 회차를 다시 볼 때만 씀
사용: s100_power_mark.py <회차 로그> --date YYYY-MM-DD (--csv F | --upower F [--saver-below 20]) [--json OUT]"""
import argparse, json, re, time, datetime
ap = argparse.ArgumentParser(); ap.add_argument("log"); ap.add_argument("--date", required=True)
ap.add_argument("--csv"); ap.add_argument("--upower"); ap.add_argument("--saver-below", type=float, default=None); ap.add_argument("--json")
a = ap.parse_args()
def ep(hms): return time.mktime(datetime.datetime.strptime(a.date + " " + hms, "%Y-%m-%d %H:%M:%S").timetuple())
segs = {}; order = []; prev = None
for l in open(a.log, errors="ignore"):
    m = re.match(r"(\d\d:\d\d:\d\d) seg (\S+) (start|end)", l)
    if not m: continue
    t = ep(m.group(1))
    if prev is not None and t < prev - 43200: t += 86400   # 자정 넘김
    prev = t
    if m.group(2) not in segs: segs[m.group(2)] = {}; order.append(m.group(2))
    segs[m.group(2)][m.group(3)] = t
P = []   # (epoch, ac, pct, profile)
if a.csv:
    for l in list(open(a.csv))[1:]:
        c = l.strip().split(",")
        if len(c) >= 6: P.append((float(c[1]), c[2], c[3], c[5]))
elif a.upower:
    for l in open(a.upower):
        c = l.split()
        if len(c) < 3: continue
        ac = "0" if c[2] == "discharging" else ("1" if c[2] in ("charging", "fully-charged", "pending-charge") else "-")
        pct = float(c[1]); pr = "power-saver(미룸)" if a.saver_below is not None and ac == "0" and pct <= a.saver_below else "-"
        P.append((float(c[0]), ac, c[1], pr))
P.sort()
def state_at(t):   # t 때 상태 = t 앞 마지막 기록(upower 는 값이 바뀔 때만 적음)
    s = None
    for p in P:
        if p[0] <= t: s = p
        else: break
    return s
out = []
for n in order:
    s = segs[n]; t0 = s.get("start"); t1 = s.get("end", t0)
    if t0 is None: continue
    pts = [state_at(t0)] + [p for p in P if t0 < p[0] <= t1]
    pts = [p for p in pts if p]
    acs = set(p[1] for p in pts); prs = set(p[3] for p in pts); pcs = [p[2] for p in pts]
    mark = "기록 없음" if not pts else ("AC" if acs == {"1"} else "배터리")
    if any(str(x).startswith("power-saver") for x in prs): mark = "배터리·절전"
    out.append(dict(seg=n, start=time.strftime("%T", time.localtime(t0)), end=time.strftime("%T", time.localtime(t1)), mark=mark,
                    ac=sorted(acs), bat_pct=[pcs[0], pcs[-1]] if pcs else None, profile=sorted(prs)))
    print(f"{n} | {out[-1]['start']}~{out[-1]['end']} | {mark} | ac {','.join(sorted(acs)) or '-'} | 배터리 {pcs[0] if pcs else '-'}->{pcs[-1] if pcs else '-'} | 프로필 {','.join(sorted(prs)) or '-'}")
if a.json: json.dump(dict(log=a.log, source=a.csv or a.upower, segs=out), open(a.json, "w"), ensure_ascii=False, indent=1)
