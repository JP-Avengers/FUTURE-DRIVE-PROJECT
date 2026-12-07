"""이미 만들어 둔 판(kind=panel)을 다른 바탕 결과 위로 그대로 옮김 (판을 다시 찾지 않음).
python carry_panels.py <판이 든 출력> <그 출력의 바탕> <새 바탕> <새 출력>
쓰는 까닭: 판 후보 찾기(census.py)는 난수라 다시 돌리면 다른 판이 나옴 → 확인해 둔 판을 새 바탕(예: --box 결과)과 합쳐 볼 때."""
import sys, os, json, shutil, glob, numpy as np
src, base, new, out = sys.argv[1:5]
if os.path.isdir(out): shutil.rmtree(out)
shutil.copytree(new, out); rs = json.load(open(os.path.join(src, "result.json"), encoding="utf-8")); ro = json.load(open(os.path.join(out, "result.json"), encoding="utf-8"))
drop = np.load(os.path.join(out, "visual_drop.npy")) | (np.load(os.path.join(src, "visual_drop.npy")) & ~np.load(os.path.join(base, "visual_drop.npy"))); k = len(ro["sheets"]); moved = []
for i, s in enumerate(rs["sheets"]):
    if s.get("kind") != "panel": continue
    for e in (".npz", ".jpg"): shutil.copy(os.path.join(src, f"sheet_{i:03d}{e}"), os.path.join(out, f"sheet_{k:03d}{e}"))
    ro["sheets"].append(s); moved.append(s); k += 1
ro["panels"] = moved; ro["panels_carried_from"] = os.path.basename(os.path.normpath(src)); np.save(os.path.join(out, "visual_drop.npy"), drop)
json.dump(ro, open(os.path.join(out, "result.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1); print("옮긴 판", len(moved), "· 판 모두", k)
