import sys, json, collections, mir
R = json.load(open(sys.argv[1])); c = collections.Counter(); rows = []
for r in R:
    lab, t = mir.judge(r); c[lab] += 1
    for k, v in t.items(): c[k] += int(v)
    geo = t["a_size"] and t["b_enclosed"] and t["b_off_floor"]
    c["a+b"] += geo; c["a+b+c"] += geo and t["c_depth_enough"] and t["c_depth_mirror"]; c["a+b+d"] += geo and t["d_photo_mirror"]; c["c+d"] += t["c_depth_enough"] and t["c_depth_mirror"] and t["d_photo_mirror"]
    rows.append((lab, sum(t.values()), r, t))
print(len(R), "proposals", dict(c))
for lab, nt, r, t in sorted(rows, key=lambda a: -a[1])[:int(sys.argv[2]) if len(sys.argv) > 2 else 12]:
    s, ph = r["score"], r["photo"]
    print(f"{lab:6s} pass {nt}/6 wall {r['wall']} d={r['d']:+.2f} x {r['x']} z {r['z']} area {r['area']:.2f} fill {r['box_fill']} enc {r['enclosed']} known {r['ring_known']} L/R/T/B {r['sides']['left']}/{r['sides']['right']}/{r['sides']['top']}/{r['sides']['bottom']} thr {r['through_rate']} nod {r['nodepth_rate']} | pts {s.get('points')} fr {s.get('frames')} ray {s.get('ray_agree')} res {s.get('ray_res_med_cm')} amb {s.get('ambiguous_share')} inf {s.get('informative_agree')} | ncc {ph.get('ncc_med')} ({ph.get('frames')} fr) ctl {ph.get('control_med')} | fails: {[k for k, v in t.items() if not v]}")
