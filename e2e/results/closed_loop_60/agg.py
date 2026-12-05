#!/usr/bin/env python3
"""60회 중간 집계(읽기 전용) — 결과 CSV 의 pass 열을 그대로 셈. 판정 · 분석 도구가 아님."""
import csv, os, sys
from collections import defaultdict
rows = []
for p in sys.argv[1:]:
    if os.path.exists(p):
        rows += list(csv.DictReader(open(p, encoding="utf-8-sig")))
T = lambda x: str(x).strip().lower() in ("true", "1")
M = ["xmobility_ft", "xmobility_zeroshot", "nav2"]
cells, by = [], defaultdict(dict)
for r in rows:
    c = (r["scenario"].replace("parking_r3_", ""), r["direction"])
    if c not in cells: cells.append(c)
    by[(r["method"], c)][r["seed"]] = r
print("행 수", len(rows), {m: sum(r["method"] == m for r in rows) for m in M})
print("%-22s %-28s %-28s %-20s" % ("칸", "파인튜닝(E6)", "제로샷", "Nav2"))
for c in cells:
    out = []
    for m in M:
        d = by.get((m, c), {})
        out.append("%d/%d " % (sum(T(r["pass"]) for r in d.values()), len(d)) + " ".join("s%s:%s" % (s, "O" if T(r["pass"]) else "X(" + r["fail_reason"][:14] + ")") for s, r in sorted(d.items())))
    print("%-22s %-28s | %-28s | %-20s" % ((c[0] + " " + c[1],) + tuple(out)))
for m in M:
    rs = [r for r in rows if r["method"] == m]
    print(m, "합계 %d/%d" % (sum(T(r["pass"]) for r in rs), len(rs)), "반복별", {s: "%d/%d" % (sum(T(r["pass"]) for r in rs if r["seed"] == s), sum(r["seed"] == s for r in rs)) for s in sorted({r["seed"] for r in rs})})
both = fo = zo = nn = 0
for c in cells:
    f, z = by.get((M[0], c), {}), by.get((M[1], c), {})
    for s in set(f) & set(z):
        a, b = T(f[s]["pass"]), T(z[s]["pass"])
        both += a and b; fo += a and not b; zo += b and not a; nn += (not a) and (not b)
print("짝(파인튜닝 대 제로샷) %d: 둘 다 통과 %d · 파인튜닝만 %d · 제로샷만 %d · 둘 다 실패 %d" % (both + fo + zo + nn, both, fo, zo, nn))
