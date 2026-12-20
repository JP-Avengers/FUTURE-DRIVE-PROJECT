"""브라우저에서 TSDF 메쉬와 3DGS 를 같은 시점에서 견주어 보는 뷰어.

    python gs_view.py <데이터셋 폴더> <학습 결과 폴더> [<학습 결과 폴더 2> ...] [--names a,b] [--port 8080] [--mesh ply] [--psnr a.csv b.csv]

띄운 뒤 브라우저에서 http://localhost:<port> (WSL 에서 띄워도 Windows 브라우저에서 같은 주소).
마우스: 왼쪽 끌기 = 돌리기 · 오른쪽 끌기 = 옮기기 · 휠 = 앞뒤.  오른쪽 패널:
    보기        반반(왼쪽 | 오른쪽) · 왼쪽만 · 오른쪽만 · 사진
    왼쪽 · 오른쪽   각 쪽에 무엇을 그릴지 — 메쉬 또는 학습 결과 가운데 하나 (결과를 둘 넘게 주면 3DGS 끼리도 견줄 수 있다)
    경계        반반일 때 나누는 자리
    검증 뷰 · 키프레임   그 사진을 찍은 카메라 자리로 옮김. '사진'은 그 자리에서만 맞는다(움직이면 그림 위에 moved 라고 나옴)
메쉬는 gs_compare.py 와 같은 방식(광선을 쏘아 정점 색, s2c.Scene)으로 그린다 — 비교 그림의 가운데 칸과 같은 그림. 면이 없는 곳 · 가우시안이 없는 곳은 같은 어두운 회색.
--names 는 그림 위에 찍을 이름(영문 — 한글은 그림에 안 찍힘, 쉼표로). --psnr 에 gs_compare.py 가 만든 csv 를 결과 순서대로 주면 고른 뷰의 PSNR 을 패널에 적는다.
GPU 메모리를 학습과 나눠 쓰므로(결과 하나에 1 ~ 3 GB) 학습이 도는 동안에는 띄워 두지 말 것.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
import traceback

import cv2
import numpy as np
import torch
import viser
import viser.transforms as vt
from gsplat import rasterization
from nerfview import Viewer
from nerfview._renderer import InterruptRenderException, Renderer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(HERE, ".."))
import s2c                                                    # noqa: E402  메쉬 그리기(Scene)
from gs_compare import load_splats, trained_near_plane        # noqa: E402

BG = 0.15                                                     # 아무것도 없는 곳의 밝기 (메쉬 · 3DGS 같게)
MODES = ("반반", "왼쪽만", "오른쪽만", "사진")
MESH = "TSDF mesh (engine)"


def tag(img, text, right=False):
    s = max(0.5, img.shape[0] / 900.0); th = max(1, round(2 * s)); (tw, tH), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, s, th)
    x0 = img.shape[1] - tw - 16 if right else 0
    cv2.rectangle(img, (x0, 0), (x0 + tw + 16, tH + 18), (0, 0, 0), -1); cv2.putText(img, text, (x0 + 8, tH + 8), cv2.FONT_HERSHEY_SIMPLEX, s, (255, 255, 255), th, cv2.LINE_AA)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset"); ap.add_argument("result", nargs="+"); ap.add_argument("--names", help="결과마다 그림에 찍을 이름 (영문, 쉼표). 기본: 결과 폴더 이름")
    ap.add_argument("--port", type=int, default=8080); ap.add_argument("--mesh", help="메쉬 ply (기본: gs_meta.json 의 mesh = build/mesh_raw.ply)")
    ap.add_argument("--psnr", nargs="*", default=[], help="gs_compare.py 의 psnr_<split>.csv (결과 순서대로) — 고른 뷰의 PSNR 을 패널에 적음"); ap.add_argument("--res", type=int, default=1080, help="그리는 그림의 가장 큰 변 (화소)")
    ap.add_argument("--selftest", action="store_true", help="서버를 띄우지 않고 보기 넷을 한 번씩 그려 보고 끝냄")
    a = ap.parse_args()
    ds = os.path.abspath(os.path.expanduser(a.dataset)); results = [os.path.abspath(os.path.expanduser(r)) for r in a.result]
    names = a.names.split(",") if a.names else [os.path.basename(r) for r in results]
    if len(names) != len(results) or len(set(names)) != len(names) or MESH in names:
        sys.exit("--names 는 결과마다 하나씩, 서로 다르게")
    meta = json.load(open(os.path.join(ds, "gs_meta.json"), encoding="utf-8")); (Wd, Hd), (W0, H0), sc = meta["size"], meta["full_size"], meta["scale"]
    frames = meta["frames"]; val = [f for f in frames if f["split"] == "val"] or frames
    bg_t = torch.full((1, 3), BG, device="cuda"); bg8 = int(round(BG * 255))
    models = []                                                # 결과마다 (가우시안 텐서들, SH 차수, near, 걸음 수)
    for r in results:
        S, step, deg, _ = load_splats(r)
        models.append(((S["means"], S["quats"], torch.exp(S["scales"]), torch.sigmoid(S["opacities"]), torch.cat([S["sh0"], S["shN"]], 1)), deg, trained_near_plane(r), step)); del S
    scene = s2c.scene_from_ply(a.mesh or meta["mesh"])
    scores = []                                                # 결과마다 {키프레임: (메쉬 PSNR, 3DGS PSNR)}
    for p in a.psnr:
        scores.append({int(r["k"]): (float(r["psnr_mesh"]), float(r["psnr_gs"])) for r in csv.DictReader(open(os.path.expanduser(p), encoding="utf-8"))})
    src = [MESH] + names                                       # 그릴 수 있는 것: 0 = 메쉬, 1.. = 학습 결과
    st = dict(mode="반반", split=0.5, left=0, right=len(src) - 1, frame=val[len(val) // 4], photo=None)          # photo = (키프레임 번호, 그림) — 마지막으로 읽은 사진 한 장

    @torch.no_grad()
    def draw_gs(m, c2w, K, W, H):
        P, deg, near, _ = models[m]
        view = torch.linalg.inv(torch.as_tensor(c2w, dtype=torch.float32, device="cuda"))[None]; Km = torch.as_tensor(K, dtype=torch.float32, device="cuda")[None]
        img, _, _ = rasterization(*P, view, Km, W, H, sh_degree=deg, near_plane=near, far_plane=1e10, backgrounds=bg_t, packed=False)
        return (img[0].clamp(0, 1) * 255).round().byte().cpu().numpy()

    def draw_mesh(c2w, K, W, H):
        # s2c.Scene.view 는 엔진 식(화소 가운데 = 정수) 내부 파라미터를 받는다 → 여기 K(화소 가운데 0.5)에서 0.5 를 뺌
        img, hit, _ = scene.view(np.asarray(c2w, np.float64), (W, H, K[0, 0], K[1, 1], K[0, 2] - .5, K[1, 2] - .5), (W, H))
        img[~hit] = bg8
        return img

    def draw(i, c2w, K, W, H):
        return draw_mesh(c2w, K, W, H) if i == 0 else draw_gs(i - 1, c2w, K, W, H)

    def draw_photo(c2w, K, W, H):
        f = st["frame"]
        if st["photo"] is None or st["photo"][0] != f["k"]:
            st["photo"] = (f["k"], cv2.imread(os.path.join(ds, "images", f["name"]), cv2.IMREAD_COLOR)[:, :, ::-1])
        fx, fy, cx, cy = f["K_full"]; Kp = np.array([[fx / sc, 0, (cx + .5) / sc], [0, fy / sc, (cy + .5) / sc], [0, 0, 1]])
        sh = np.array([[1, 0, .5], [0, 1, .5], [0, 0, 1.]]); M = np.linalg.inv(sh) @ K @ np.linalg.inv(Kp) @ sh          # 같은 자리 · 같은 방향이면 내부 파라미터만 바꾸면 됨
        img = cv2.warpPerspective(st["photo"][1], M, (W, H), flags=cv2.INTER_AREA if H < Hd else cv2.INTER_LINEAR, borderValue=(bg8, bg8, bg8))
        T = np.array(f["c2w"]); dpos = float(np.linalg.norm(T[:3, 3] - c2w[:3, 3])); dang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(T[:3, :3].T @ c2w[:3, :3]) - 1) / 2))))
        tag(img, f"Photo kf {f['k']} ({f['split']})" + ("" if dpos < 0.03 and dang < 1.0 else "  - camera moved, not this viewpoint"))
        return img

    def paint(camera_state, W, H):
        c2w = np.asarray(camera_state.c2w, np.float64); K = np.asarray(camera_state.get_K((W, H)), np.float64); mode, L, R = st["mode"], st["left"], st["right"]
        if mode == "사진":
            return draw_photo(c2w, K, W, H)
        if mode in ("왼쪽만", "오른쪽만"):
            i = L if mode == "왼쪽만" else R; img = np.ascontiguousarray(draw(i, c2w, K, W, H)); tag(img, src[i])
            return img
        img = np.ascontiguousarray(draw(R, c2w, K, W, H)); x = int(round(W * st["split"]))
        if x > 0 and L != R:
            img[:, :x] = draw(L, c2w, K, W, H)[:, :x]
        tag(img, src[L]); tag(img, src[R], right=True)
        cv2.line(img, (x, 0), (x, H - 1), (0, 0, 0), 4); cv2.line(img, (x, 0), (x, H - 1), (255, 255, 255), 2)
        return img

    def render(camera_state, tab):
        W, H = tab.viewer_width, tab.viewer_height; t0 = time.time()
        try:
            img = paint(camera_state, W, H)
        except InterruptRenderException:
            raise
        except Exception:                                      # 뷰어는 그리다 난 예외에 프로세스를 끝낸다 → 여기서 잡고 그림에 적음
            traceback.print_exc(); img = np.full((H, W, 3), bg8, np.uint8); tag(img, "render error - see the server log")
        st["n"] = st.get("n", 0) + 1
        if st["n"] <= 3:                                       # 처음 몇 장만 적어 둠 — 브라우저까지 그림이 가는지 보려는 것
            print(f"[gs_view] 그림 {st['n']}: {st['mode']} {W}×{H} {(time.time() - t0) * 1000:.0f} ms", flush=True)
        return img

    if a.selftest:
        class Cam:
            fov = 2 * math.atan(H0 / 2 / st["frame"]["K_full"][1]); aspect = 16 / 9; c2w = np.array(st["frame"]["c2w"])
            def get_K(self, wh):
                f = wh[1] / 2 / math.tan(self.fov / 2); return np.array([[f, 0, wh[0] / 2], [0, f, wh[1] / 2], [0, 0, 1.]])
        class Tab:
            viewer_width, viewer_height = 1920, 1080
        out = os.path.join(results[-1], "view_selftest"); os.makedirs(out, exist_ok=True)
        tests = [(m, 0, len(src) - 1) for m in MODES] + ([("반반", 1, len(src) - 1)] if len(src) > 2 else [])
        for i, (m, L, R) in enumerate(tests):
            st.update(mode=m, left=L, right=R); render(Cam(), Tab()); t0 = time.time(); img = render(Cam(), Tab()); dt = time.time() - t0
            cv2.imwrite(os.path.join(out, f"mode{i}.jpg"), img[:, :, ::-1]); print(f"[gs_view] selftest {i} {m} {src[L]} | {src[R]} {img.shape} {dt * 1000:.0f} ms")
        print("[gs_view] selftest ->", out)
        return

    low = Renderer._get_img_wh                                 # 움직이는 동안 뷰어가 고르는 크기는 너무 작아질 때가 있음(메쉬는 작게 그려도 시간이 비슷해서) → 세로 360 아래로는 안 내려가게
    def not_too_small(self, aspect):
        W, H = low(self, aspect)
        return (W, H) if H >= min(360, a.res) else (max(1, int(min(360, a.res) * aspect)), min(360, a.res))
    Renderer._get_img_wh = not_too_small
    T0 = np.array(st["frame"]["c2w"]); K0 = np.array([[500., 0, 320], [0, 500., 180], [0, 0, 1]])
    for i in range(len(src)):
        draw(i, T0, K0, 640, 360)                              # 첫 그림이 몇 초씩 걸리지 않게 미리 한 번
    server = viser.ViserServer(port=a.port, verbose=False); server.scene.set_up_direction("+z")
    viewer = Viewer(server=server, render_fn=render, mode="rendering")
    viewer.render_tab_state.viewer_res = a.res; viewer.render_tab_state.num_view_rays_per_sec = 2e6          # 뷰어 기본(1e5)은 처음 그림이 우표만 함
    try:
        viewer._rendering_tab_handles["viewer_res_slider"].value = a.res
    except Exception:
        pass
    server.gui.set_panel_label("TSDF 메쉬 ↔ 3DGS")
    btn = ["메쉬"] + names                                      # 패널의 단추 이름 (src 와 같은 순서)

    def describe():
        f = st["frame"]
        s = f"**왼쪽 = {btn[st['left']]} · 오른쪽 = {btn[st['right']]}** (같은 카메라)  \n"
        s += f"뷰: kf {f['k']} ({'검증 — 학습에 안 쓴 사진' if f['split'] == 'val' else '학습에 쓴 사진'})"
        got = [(names[j], sc_[f["k"]]) for j, sc_ in enumerate(scores) if f["k"] in sc_]
        if got:
            s += f"  \n사진과의 PSNR: 메쉬 {got[0][1][0]:.1f} dB" + "".join(f" · {n} {v[1]:.1f} dB" for n, v in got)
        return s

    def place(client, f):
        T = np.array(f["c2w"])
        with client.atomic():
            client.camera.wxyz = vt.SO3.from_matrix(T[:3, :3]).wxyz; client.camera.position = T[:3, 3]; client.camera.fov = 2 * math.atan(H0 / 2 / f["K_full"][1])

    def goto(f):
        st["frame"] = f; info.content = describe()
        for c in server.get_clients().values():
            place(c, f)
        viewer.rerender(None)

    server.gui.add_markdown("  \n".join(f"{n}: 가우시안 {len(m[0][0]):,}개 · {m[3]:,} 걸음" for n, m in zip(names, models)) + f"  \n사진 {len(frames):,}장 (검증 {len(val):,})", order=-21)
    b_mode = server.gui.add_button_group("보기", MODES, order=-20)
    b_left = server.gui.add_button_group("왼쪽", btn, order=-19); b_right = server.gui.add_button_group("오른쪽", btn, order=-18)
    s_split = server.gui.add_slider("경계", min=0.0, max=1.0, step=0.01, initial_value=0.5, order=-17)
    s_val = server.gui.add_slider("검증 뷰", min=0, max=len(val) - 1, step=1, initial_value=len(val) // 4, order=-16, hint="학습에 쓰지 않은 사진의 카메라 자리로")
    s_all = server.gui.add_slider("키프레임 (전체)", min=0, max=len(frames) - 1, step=1, initial_value=st["frame"]["i"], order=-15, hint="모든 사진의 카메라 자리로")
    info = server.gui.add_markdown(describe(), order=-14)

    @b_mode.on_click
    def _(e):
        st["mode"] = e.target.value; viewer.rerender(None)

    @b_left.on_click
    def _(e):
        st["left"] = btn.index(e.target.value); info.content = describe(); viewer.rerender(None)

    @b_right.on_click
    def _(e):
        st["right"] = btn.index(e.target.value); info.content = describe(); viewer.rerender(None)

    @s_split.on_update
    def _(_):
        st["split"] = float(s_split.value); viewer.rerender(None)

    @s_val.on_update
    def _(_):
        goto(val[int(s_val.value)])

    @s_all.on_update
    def _(_):
        goto(frames[int(s_all.value)])

    @server.on_client_connect
    def _(client):
        send = client.scene.set_background_image                # 뷰어 기본 JPEG 품질(멈췄을 때 70 · 움직일 때 40)을 올림 — 눈으로 견주는 용도
        def sharper(image, format="auto", *, jpeg_quality=None, depth=None):
            return send(image, format=format, jpeg_quality=None if jpeg_quality is None else (93 if jpeg_quality >= 70 else 60), depth=depth)
        client.scene.set_background_image = sharper
        place(client, st["frame"]); st["n"] = 0
        print(f"[gs_view] 브라우저 연결 (client {client.client_id})", flush=True)

    print(f"[gs_view] http://localhost:{a.port}  ·  {os.path.basename(ds)} · " + " · ".join(f"{n} ({len(m[0][0]):,}개, near {m[2]} m)" for n, m in zip(names, models)), flush=True)
    while True:
        time.sleep(3600)


if __name__ == "__main__":
    main()
