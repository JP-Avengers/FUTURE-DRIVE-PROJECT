"""두 scan2sim 결과 폴더가 같은지 — 키프레임 파일 · 자세 · 메쉬 · USD · 지도 · 진단 수치 (시간 항목은 빼고). usage: python -I cmp_out.py <A> <B>"""
import hashlib
import json
import os
import sys

SKIP = {"seconds", "timing", "peak_rss_mb", "built", "patch_seconds", "read_wait_s"}


def strip(o):
    if isinstance(o, dict):
        return {k: strip(v) for k, v in o.items() if k not in SKIP}
    if isinstance(o, list):
        return [strip(v) for v in o]
    return o


def h(p):
    with open(p, "rb") as f:
        return hashlib.sha256(f.read()).hexdigest()[:12]


def tree(root):
    out = {}
    for dp, _, fs in os.walk(root):
        for f in fs:
            p = os.path.join(dp, f)
            out[os.path.relpath(p, root).replace(os.sep, "/")] = h(p)
    return out


def main():
    A, B = sys.argv[1:3]
    same = True
    for sub in ("input_map/keyframes/rgb", "input_map/keyframes/depth", "input_map/keyframes/full", "input_map/keyframes/calib"):
        a, b = tree(os.path.join(A, sub)), tree(os.path.join(B, sub))
        d = [k for k in set(a) | set(b) if a.get(k) != b.get(k)]
        print(f"{sub:34s} {len(a):5d} vs {len(b):5d} files, differ {len(d)}" + (f" e.g. {sorted(d)[:3]}" if d else ""))
        same &= not d
    for f in ("input_map/trajectory_camera_optical.txt", "input_map/keyframes/full/index.json", "build/mesh_raw.ply", "build/visual.ply", "build/ground.npz",
              "bundle/nav2/map.pgm", "preview.glb", "build/floor_patch.ply"):
        pa, pb = os.path.join(A, f), os.path.join(B, f)
        if not (os.path.exists(pa) or os.path.exists(pb)):
            continue
        ok = os.path.exists(pa) and os.path.exists(pb) and h(pa) == h(pb)
        print(f"{f:34s} {'same' if ok else 'DIFF'}")
        same &= ok
    usd = [f for f in os.listdir(os.path.join(A, "build", "usd")) if f.endswith(".usdc")] if os.path.isdir(os.path.join(A, "build", "usd")) else []
    for f in usd:
        pa, pb = os.path.join(A, "build", "usd", f), os.path.join(B, "build", "usd", f)
        ok = os.path.exists(pb) and h(pa) == h(pb)
        print(f"{'build/usd/' + f:34s} {'same' if ok else 'DIFF (prim 순서 · 보정 경로 차이일 수 있음)'}")
    for f in ("input_map/stray_meta.json", "build/tsdf_meta.json", "build/pose_fix.json", "build/report.json", "defects_before.json", "defects_after.json",
              "input_map/stray_quality.json", "input_map/stray_revisit.json"):
        pa, pb = os.path.join(A, f), os.path.join(B, f)
        if not (os.path.exists(pa) and os.path.exists(pb)):
            print(f"{f:34s} {'missing in one' if os.path.exists(pa) != os.path.exists(pb) else '-'}")
            same &= os.path.exists(pa) == os.path.exists(pb)
            continue
        a, b = strip(json.load(open(pa, encoding="utf-8"))), strip(json.load(open(pb, encoding="utf-8")))
        if f.endswith("report.json") and "usd" in a:
            for x in (a, b):
                x["usd"].pop("scene", None), x["usd"].pop("mesh", None), x.pop("name", None), x.get("input", {}).pop("root", None)
        ok = a == b
        if not ok:
            keys = [k for k in set(a) | set(b) if a.get(k) != b.get(k)] if isinstance(a, dict) else ["?"]
            print(f"{f:34s} DIFF keys {sorted(keys)[:8]}")
        else:
            print(f"{f:34s} same")
        same &= ok
    try:
        ra, rb = json.load(open(os.path.join(A, "report.json"), encoding="utf-8")), json.load(open(os.path.join(B, "report.json"), encoding="utf-8"))
    except FileNotFoundError as e:
        print("report.json 없음 (실행이 끝나지 않음):", e)
        print("DIFFERENCES")
        return
    for sa, sb in zip(ra["stages"], rb["stages"]):
        ok = strip(sa) == strip(sb)
        print(f"stage {sa['stage']:10s} {sa['seconds']:7.1f} → {sb['seconds']:7.1f} s  {'same' if ok else 'DIFF'}")
        if not ok:
            ma, mb = strip(sa.get("metrics") or {}), strip(sb.get("metrics") or {})
            print("    keys:", sorted(k for k in set(ma) | set(mb) if ma.get(k) != mb.get(k))[:10], "| summary same" if sa["summary"] == sb["summary"] else "| summary differs")
        same &= ok
    print("TOTAL", sum(s["seconds"] for s in ra["stages"]), "→", sum(s["seconds"] for s in rb["stages"]), "s")
    print("ALL_SAME" if same else "DIFFERENCES")


if __name__ == "__main__":
    main()
