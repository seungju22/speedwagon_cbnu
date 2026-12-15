# show shortest path details for given pairs, optional banned roads
import os, sys, math, json
sys.argv = [sys.argv[0], sys.argv[1], sys.argv[2], ""] + sys.argv[3:]
pairs = sys.argv[4].split(",")
banroads = set(int(x) for x in sys.argv[5].split(",")) if len(sys.argv) > 5 and sys.argv[5] else set()
import os
src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "route_dryrun.py")).read().split("R = json.load(open(routef))")[0]
exec(src)
R = json.load(open(routef))
for k, l in L.items():
    try:
        if int(l["tags"].get("xodr_road", -1)) in banroads:
            ban.add(k)
    except ValueError:
        pass
stops = []
for s in R["stops"]:
    g = s["goal"]; yaw = g.get("yaw_deg")
    if yaw is None: yaw = math.degrees(2 * math.atan2(g["qz"], g["qw"]))
    stops.append((s["name"], lanelet_at(g["x"], g["y"], yaw)[0], (g["x"], g["y"])))
valid = set()
for sg in R["segments"]: valid |= set(int(x) for x in sg.get("roads", []))
for pr in pairs:
    a, b = [int(x) - 1 for x in pr.split("-")]
    d, path = shortest(stops[a][1], stops[b][1])
    print(f"== {pr} {stops[a][0]} -> {stops[b][0]}: {d}")
    if not path: continue
    last = None
    for p in path:
        rd = L[p]["tags"].get("xodr_road", "?")
        c = L[p]["cl"][5]
        tag = "" if (rd.lstrip('-').isdigit() and int(rd) in valid) else " OFF"
        if rd != last:
            print(f"   ll {p} road {rd}{tag} at ({c[0]:.0f},{c[1]:.0f}) len {L[p]['len']:.0f} turn {L[p]['turn']:.0f}")
        last = rd
