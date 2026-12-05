#!/usr/bin/env python3
"""60회 발표용 궤적 그림(16:9, 큰 글자) — 한 칸(시나리오 · 방향)에 방법별 궤적을 겹침 (D, 12.06). 결과 폴더 전용(도구 아님).

방식은 e2e/results/closed_loop_demo_11_17/traj_fig.py 그대로(그 파일의 load_run · 사영 · 장애물 그리기를 불러 씀, 고치지 않음):
왼쪽 = 위에서 본 그림(기준선 · 이탈 한도 · 장애물 · 궤적), 오른쪽 = 펼친 그림(기준선 길이 s × 옆 위치, 반시계는 축을 뒤집음).
쓰기 (레포 루트에서):
  python3 e2e/results/closed_loop_60/fig60.py "제로샷=<zs>/runs/parking_r3_lap_ccw_s?.json" "파인튜닝(E6)=<ft>/runs/parking_r3_lap_ccw_s?.json" \
      --out e2e/results/closed_loop_60/fig_lap_ccw.png --title "..."
필요: numpy · pyyaml · matplotlib.
"""
import argparse, glob, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.environ.get("FD_REPO") or os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.join(REPO, "e2e", "results", "closed_loop_demo_11_17"))
sys.path.insert(0, os.path.join(REPO, "eval"))
import traj_fig as TF  # noqa: E402
OP = TF.OP
COL = {0: "#1f77b4", 1: "#d62728", 2: "#2ca02c"}
FS = 20


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("groups", nargs="+")
    ap.add_argument("--route", default=os.path.join(REPO, "eval", "routes", "parking_r3_cw.csv"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--title", default="")
    a = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    ko = TF.set_font()
    matplotlib.rcParams.update({"font.size": FS})
    route = OP.load_route(a.route)
    R, seg, S = route
    L = S[-1]
    groups = []
    for g in a.groups:
        name, pat = g.split("=", 1)
        runs = [r for r in (TF.load_run(f, route) for f in sorted(glob.glob(pat)) if not f.endswith(".meta.json")) if r is not None and r["sc"] is not None]
        if not runs:
            sys.exit("회 JSON 없음: " + pat)
        groups.append((name, runs))
    allr = [r for _, rs in groups for r in rs]
    sc, direction = allr[0]["sc"], allr[0]["direction"]
    limit = float(sc.get("deviation_limit_m", 2.0))
    fig = plt.figure(figsize=(16, 9))
    ax = fig.add_axes([0.065, 0.10, 0.41, 0.70])
    bx = fig.add_axes([0.565, 0.10, 0.42, 0.70])
    ax.plot(R[:, 0], R[:, 1], color="0.35", lw=2.0, zorder=1)
    n = np.c_[-seg[:, 1], seg[:, 0]] / np.maximum(np.hypot(seg[:, 0], seg[:, 1]), 1e-9)[:, None]
    mid = (R[:-1] + R[1:]) / 2
    for sg in (1, -1):
        e = mid + sg * limit * n
        ax.plot(e[:, 0], e[:, 1], color="#c00000", lw=1.6, ls="--", zorder=1)
    for o in sc.get("obstacles") or []:
        TF.draw_obstacle_map(ax, o, route)
        TF.draw_obstacle_strip(bx, o)
    for c0, c1 in TF.corners(route):
        bx.axvspan(c0 - 0.5, c1 + 0.5, color="0.92", lw=0, zorder=0)
    bx.axhline(0, color="0.35", lw=2.0, zorder=1)
    for sg in (1, -1):
        bx.axhline(sg * limit, color="#c00000", lw=1.6, ls="--", zorder=1)
    handles = [Line2D([], [], color="0.35", lw=2.0), Line2D([], [], color="#c00000", ls="--", lw=1.6)]
    labels = ["기준선", "이탈 한도 ±%g m" % limit]
    for gi, (name, runs) in enumerate(groups):
        col = COL[gi % 3]
        for r in runs:
            ax.plot(r["x"], r["y"], color=col, lw=2.6, alpha=0.8, zorder=3 + gi)
            s, lat = r["s"], r["lat"]
            brk = np.where(np.abs(np.diff(s)) > L / 2)[0] + 1
            for ss, ll in zip(np.split(s, brk), np.split(lat, brk)):
                bx.plot(ss, ll, color=col, lw=2.6, alpha=0.8, zorder=3 + gi)
            if not r["pass"]:
                ax.plot(r["x"][-1], r["y"][-1], marker="x", ms=18, mew=4, color=col, zorder=7)
                bx.plot(s[-1], np.clip(lat[-1], -limit - 0.6, limit + 0.6), marker="x", ms=18, mew=4, color=col, zorder=7)
        handles.append(Line2D([], [], color=col, lw=4))
        labels.append("%s — %d회 중 %d회 통과" % (name, len(runs), sum(r["pass"] for r in runs)))
    handles.append(Line2D([], [], color="k", marker="x", ls="", ms=14, mew=3))
    labels.append("실패한 회가 끝난 자리")
    j0 = allr[0]["j"]
    ax.plot(allr[0]["x"][0], allr[0]["y"][0], marker="o", ms=14, mfc="w", mec="k", mew=2.5, zorder=8)
    ax.annotate("출발", (allr[0]["x"][0], allr[0]["y"][0]), textcoords="offset points", xytext=(12, 10), fontsize=FS)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title("위에서 본 궤적", fontsize=FS + 2)
    ax.grid(True, color="0.93", lw=0.8)
    bx.set_xlim((L, 0) if direction == "ccw" else (0, L))
    bx.set_ylim(-limit - 0.8, limit + 0.8)
    bx.set_xlabel("기준선을 따라 간 거리 s (m)" + (" · 반시계라 축을 뒤집음" if direction == "ccw" else ""))
    bx.set_ylabel("기준선에서 옆으로 벗어난 거리 (m)")
    bx.set_title("기준선 대비 이탈 (진행 →, 회색 띠 = 코너)", fontsize=FS + 2)
    bx.grid(True, axis="x", color="0.92", lw=0.8)
    fig.legend(handles, labels, loc="upper center", ncol=len(handles), fontsize=FS - 3, frameon=False, bbox_to_anchor=(0.5, 0.945),
               columnspacing=1.2, handlelength=1.6)
    if a.title:
        fig.suptitle(a.title, fontsize=FS + 4, y=0.995)
    fig.savefig(a.out, dpi=120)
    for name, runs in groups:
        for r in runs:
            print(name, os.path.basename(r["path"]), direction, "통과" if r["pass"] else "실패", "최대 |옆| %.2f" % np.max(np.abs(r["lat"])), r["why"])
    print("→", a.out, "한글 글꼴", ko)


if __name__ == "__main__":
    main()
