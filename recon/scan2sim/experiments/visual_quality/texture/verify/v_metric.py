"""verifier's own scores on renders made by evalx (same masks: plane = where A has a sheet).
python v_metric.py <eval_dir with renders/> <A_dir> <out.json> labels=base,A,.. ks=..
own measures: edge F1 with skimage canny + distance transform at tolerance 1/3/5 px ; low-frequency colour error (patchiness): mean |blur(render) - blur(photo)| in CIELAB dE, blur sigma 12 px,
after removing the global per-view mean offset ; gradient energy ratio"""
import sys, os, json, numpy as np, cv2
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1"); sys.dont_write_bytecode = True
TEX = "<SCRATCH>/vt2/texture"; sys.path.insert(0, TEX)
import txu, evalx; import s2c, cmpv
from skimage import feature, color
from scipy import ndimage as ndi
ed, A_dir, outj = sys.argv[1:4]; kw = dict(a.split("=", 1) for a in sys.argv[4:]); labels = kw["labels"].split(","); ks = [int(x) for x in kw["ks"].split(",")]
job = kw.get("job", s2c.LAB); d = s2c.load(job); G, sc_base, sc_A = cmpv.scenes(job, A_dir); size = (960, 720); res = {}
def rd(n): return cv2.imread(os.path.join(ed, "renders", n))[:, :, ::-1]
for k in ks:
    K = (1920, 1440) + tuple(d["Kfull"][k]); T = d["T_scene"] @ d["P_fix"][k]; _, hitA, txA = evalx.cast_view(sc_A, T, K, size); _, hitB, _ = evalx.cast_view(sc_base, T, K, size)
    ph = rd(f"photo_{k}.png"); gp = cv2.cvtColor(ph, cv2.COLOR_RGB2GRAY).astype(np.float32) / 255; common = hitA & hitB
    masks = dict(plane=common & (txA >= 0), other=common & (txA < 0)); res[k] = {}
    ep = feature.canny(gp, sigma=1.5, low_threshold=0.03, high_threshold=0.08); labp = color.rgb2lab(cv2.GaussianBlur(ph, (0, 0), 12))
    for l in labels:
        im = rd(f"{l}_{k}.png"); g = cv2.cvtColor(im, cv2.COLOR_RGB2GRAY).astype(np.float32) / 255; e = feature.canny(g, sigma=1.5, low_threshold=0.03, high_threshold=0.08)
        dp, de = ndi.distance_transform_edt(~ep), ndi.distance_transform_edt(~e); labr = color.rgb2lab(cv2.GaussianBlur(im, (0, 0), 12)); res[k][l] = {}
        for reg, m in masks.items():
            m = cv2.erode(m.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
            if m.sum() < 2000: continue
            r = dict(px=int(m.sum()), edges_photo=int((ep & m).sum()), edges_render=int((e & m).sum()))
            for tol in (1, 3, 5):
                rec = float(((de <= tol) & ep & m).sum() / max((ep & m).sum(), 1)); pre = float(((dp <= tol) & e & m).sum() / max((e & m).sum(), 1)); r[f"f1_{tol}"] = 2 * pre * rec / max(pre + rec, 1e-9); r[f"rec_{tol}"] = rec; r[f"pre_{tol}"] = pre
            dl = labr[m] - labp[m]; dl = dl - np.median(dl, 0); r["lowfreq_dE"] = float(np.linalg.norm(dl, axis=1).mean()); r["lowfreq_dE_p95"] = float(np.percentile(np.linalg.norm(dl, axis=1), 95))
            gx = lambda a: np.hypot(cv2.Sobel(a, cv2.CV_32F, 1, 0), cv2.Sobel(a, cv2.CV_32F, 0, 1)); r["grad_ratio"] = float(gx(g)[m].mean() / max(gx(gp)[m].mean(), 1e-6)); res[k][l][reg] = r
summ = {}
for l in labels:
    summ[l] = {}
    for reg in ("plane", "other"):
        v = [res[k][l][reg] for k in ks if reg in res[k][l]]
        summ[l][reg] = {q: round(float(np.mean([x[q] for x in v])), 4) for q in ("f1_1", "f1_3", "f1_5", "pre_3", "rec_3", "lowfreq_dE", "lowfreq_dE_p95", "grad_ratio")}
json.dump(dict(summary=summ, per_view={str(k): v for k, v in res.items()}), open(outj, "w"), indent=1)
for reg in ("plane", "other"):
    print("--- own scores, region", reg, "mean of", len(ks), "views:   f1@1px f1@3px f1@5px pre@3 rec@3 lowfreq_dE dE_p95 grad_ratio")
    for l in labels: print(f"   {l:12s}", "  ".join(f"{x:6.3f}" for x in summ[l][reg].values()))
    for q in ("f1_3", "lowfreq_dE"):
        print("   per view", q, {k: {l: round(res[k][l][reg][q], 3) for l in labels if reg in res[k][l]} for k in ks})
