s = open("pfeat.py", encoding="utf-8").read()
s = s.replace("def optimise(P0, odo, loops, tilt_ref=None, sig_tilt_deg=0.3, sig_anchor_t=1.0, sig_anchor_yaw_deg=20.0,",
              "def optimise(P0, odo, loops, tilt_ref=None, pos_ref=None, sig_tilt_deg=0.3, sig_anchor_t=1.0, huber_anchor=2.0, sig_anchor_yaw_deg=20.0,")
s = s.replace("t_ref = P0[:, :3, 3].copy()", "t_ref = (pos_ref if pos_ref is not None else P0)[:, :3, 3].copy()")
s = s.replace("        r = (P[:, :3, 3] - t_ref) * s_t; Jt = P[:, :3, :3] * s_t\n",
              "        r = (P[:, :3, 3] - t_ref) * s_t; wa = np.sqrt(np.minimum(1.0, huber_anchor / np.maximum(np.linalg.norm(r, axis=1), 1e-9)))   # Huber (IRLS)\n        r = r * wa[:, None]; Jt = P[:, :3, :3] * (s_t * wa)[:, None, None]\n")
open("pfeat.py", "w", encoding="utf-8").write(s)
t = open("t_opt.py", encoding="utf-8").read()
t = t.replace('P, info = pf.optimise(d[init], odo, loops, tilt_ref=d["P_raw"])', 'P, info = pf.optimise(d[init], odo, loops, tilt_ref=d["P_raw"], pos_ref=d["P_fix"], sig_anchor_t=float(os.environ.get("SA","1.0")), sig_tilt_deg=float(os.environ.get("TILT","0.3")))')
t = t.replace('''for nm, PP in (("P_fix", d["P_fix"]), ("new", P)):''', '''for nm, PP in (("new", P),):''')
open("t_opt.py", "w", encoding="utf-8").write(t)
