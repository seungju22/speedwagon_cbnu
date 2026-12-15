#!/usr/bin/env python3
"""셔틀 판단 기록(/tmp/shuttle/shuttle_log_*.jsonl) 요약 -> 발표·보고서용 표.

    python3 tools/log_summary.py <기록.jsonl> [더 많은 기록...] [--md 결과.md]
    # 컨테이너에서 꺼내기: docker cp i1_aw:/tmp/shuttle ./shuttle_logs

보는 것: 정차(정차 오차, 목표 앞 정지를 도착으로 처리한 횟수), 호출 대기 시간, 유턴 대기, 이유 있는 정지,
막힘·자율주행 풀림·경로 사라짐·계획 죽음, 비상정지, 출발 실패
"""
import argparse
import json
import statistics as st
import sys


def load(paths):
    out = []
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        out.append(json.loads(line))
                    except ValueError:
                        pass
    return out


def stats(xs, unit=""):
    if not xs:
        return "-"
    xs = sorted(xs)
    return (f"{len(xs)}회, 평균 {st.mean(xs):.2f}{unit}, 중간 {st.median(xs):.2f}{unit}, "
            f"최대 {xs[-1]:.2f}{unit}")


def summarize(ev):
    by = lambda name: [e for e in ev if e.get("event") == name]   # noqa: E731
    arr = [e for e in by("arrive") if e.get("stop_err_m") is not None]
    door = [e for e in arr if e.get("door")]
    rows = [
        ("기록 시간", f'{ev[-1]["t"] - ev[0]["t"]:.0f}초' if len(ev) > 1 else "-"),
        ("정차 (문 열림)", f"{len(door)}회"),
        ("정차 오차 (문 열린 정차)", stats([e["stop_err_m"] for e in door], " m")),
        ("목표 앞 정지를 도착으로 처리 (목표까지)", stats([e["dist_m"] for e in by("arrive_near")], " m")),
        ("호출 대기 (누르고 문 열릴 때까지)", stats([e["waited_s"] for e in by("served_station")], "초")),
        ("유턴 대기", stats([e["wait_s"] for e in by("uturn_release")], "초")),
        ("유턴 그냥 돎 / 기다린 뒤 돎", f'{len(by("uturn_done")) - len(by("uturn_release"))} / {len(by("uturn_release"))}'
         if by("uturn_done") else f'- / {len(by("uturn_release"))}'),
        ("이유 있는 정지", f'{len(by("stop_reason"))}회 ' + ", ".join(sorted({e.get("why", "")[:20] for e in by("stop_reason")}))[:120]),
        ("막힘 1단계(경로 다시 걸기) / 2단계(경고)",
         f'{sum(1 for e in by("watchdog_stuck") if e.get("stage") == 1)} / {sum(1 for e in by("watchdog_stuck") if e.get("stage") == 2)}'),
        ("자율주행 풀림 / 경로 사라짐", f'{len(by("watchdog_disengaged"))} / {len(by("watchdog_route_lost"))}'),
        ("계획 출력 끊김(컨테이너 죽음)", f'{len(by("watchdog_planner_dead"))}회'),
        ("구간 경유점 지남", f'{len(by("pass_via_point"))}회'),
        ("비상정지", f'{len(by("estop"))}회'),
        ("출발·재시도 실패로 멈춤", f'{len(by("halt"))}회'),
    ]
    per_stop = {}
    for e in door:
        per_stop.setdefault(e.get("stop_name", e.get("stop")), []).append(e["stop_err_m"])
    return rows, per_stop


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("--md", help="마크다운 표로도 저장")
    a = ap.parse_args()
    ev = sorted(load(a.logs), key=lambda e: e.get("t", 0))
    if not ev:
        sys.exit("기록이 비어 있음")
    rows, per_stop = summarize(ev)
    w = max(len(k) for k, _ in rows)
    for k, v in rows:
        print(f"{k:<{w}}  {v}")
    if per_stop:
        print("\n정류장별 정차 오차")
        for k, xs in per_stop.items():
            print(f"  {k:<8} {stats(xs, ' m')}")
    if a.md:
        with open(a.md, "w", encoding="utf-8") as f:
            f.write("| 항목 | 값 |\n|---|---|\n")
            for k, v in rows:
                f.write(f"| {k} | {v} |\n")
            if per_stop:
                f.write("\n| 정류장 | 정차 오차 |\n|---|---|\n")
                for k, xs in per_stop.items():
                    f.write(f"| {k} | {stats(xs, ' m')} |\n")
        print(f"\n-> {a.md}")


if __name__ == "__main__":
    main()
