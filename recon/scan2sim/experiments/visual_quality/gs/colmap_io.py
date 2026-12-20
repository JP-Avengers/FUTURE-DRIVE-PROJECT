"""COLMAP 바이너리 모델(cameras.bin · images.bin · points3D.bin) 쓰기 · 읽기. numpy 만 쓴다.
형식: https://colmap.github.io/format.html#binary-file-format (리틀 엔디언, 채움 없음)

지켜야 하는 약속 두 가지
- 자세는 '세계 → 카메라' (X_cam = R · X_world + t), 사원수는 (qw, qx, qy, qz). 카메라 좌표는 x 오른쪽 · y 아래 · z 앞 — 엔진의 '카메라 광학'과 같다.
- 화소 좌표는 왼쪽 위 화소의 모서리가 (0, 0), 화소 가운데가 (0.5, 0.5). 엔진 · OpenCV 는 화소 가운데가 (0, 0) 이므로 주점(cx, cy)에 0.5 를 더해 넘긴다(gs_export.py 가 함).
"""
import struct

import numpy as np

CAMERA_MODELS = {0: ("SIMPLE_PINHOLE", 3), 1: ("PINHOLE", 4), 2: ("SIMPLE_RADIAL", 4), 3: ("RADIAL", 5), 4: ("OPENCV", 8), 5: ("OPENCV_FISHEYE", 8)}
PINHOLE = 1
_POINT = np.dtype([("id", "<u8"), ("xyz", "<f8", 3), ("rgb", "u1", 3), ("err", "<f8"), ("track", "<u8")])      # 51 바이트 (track = 0 이면 뒤에 아무것도 없음)


def rotmat2qvec(R):
    """3×3 회전 → (qw, qx, qy, qz), qw ≥ 0. COLMAP scripts/python/read_write_model.py 와 같은 식"""
    Rxx, Ryx, Rzx, Rxy, Ryy, Rzy, Rxz, Ryz, Rzz = np.asarray(R, np.float64).flat
    K = np.array([[Rxx - Ryy - Rzz, 0, 0, 0],
                  [Ryx + Rxy, Ryy - Rxx - Rzz, 0, 0],
                  [Rzx + Rxz, Rzy + Ryz, Rzz - Rxx - Ryy, 0],
                  [Ryz - Rzy, Rzx - Rxz, Rxy - Ryx, Rxx + Ryy + Rzz]]) / 3.0
    vals, vecs = np.linalg.eigh(K)
    q = vecs[[3, 0, 1, 2], np.argmax(vals)]
    return -q if q[0] < 0 else q


def qvec2rotmat(q):
    w, x, y, z = np.asarray(q, np.float64) / np.linalg.norm(q)
    return np.array([[1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * w * z, 2 * z * x + 2 * w * y],
                     [2 * x * y + 2 * w * z, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * w * x],
                     [2 * z * x - 2 * w * y, 2 * y * z + 2 * w * x, 1 - 2 * x * x - 2 * y * y]])


def c2w_to_colmap(T):
    """카메라 → 세계 4×4 → (qvec, tvec) (세계 → 카메라)"""
    R = np.asarray(T, np.float64)[:3, :3].T
    return rotmat2qvec(R), -R @ np.asarray(T, np.float64)[:3, 3]


def colmap_to_c2w(q, t):
    R = qvec2rotmat(q); T = np.eye(4); T[:3, :3] = R.T; T[:3, 3] = -R.T @ np.asarray(t, np.float64)
    return T


def write_cameras_bin(path, cameras):
    """cameras = [(camera_id, model_id, width, height, params)]"""
    with open(path, "wb") as f:
        f.write(struct.pack("<Q", len(cameras)))
        for cid, model, w, h, params in cameras:
            assert len(params) == CAMERA_MODELS[model][1], (model, params)
            f.write(struct.pack("<iiQQ", int(cid), int(model), int(w), int(h)))
            f.write(struct.pack(f"<{len(params)}d", *[float(p) for p in params]))


def write_images_bin(path, images):
    """images = [(image_id, qvec, tvec, camera_id, name)] — 2D 점은 쓰지 않는다(0개)"""
    with open(path, "wb") as f:
        f.write(struct.pack("<Q", len(images)))
        for iid, q, t, cid, name in images:
            f.write(struct.pack("<I4d3dI", int(iid), *[float(x) for x in q], *[float(x) for x in t], int(cid)))
            f.write(name.encode("utf-8") + b"\x00")
            f.write(struct.pack("<Q", 0))


def write_points3d_bin(path, xyz, rgb, err=0.0):
    """xyz (N×3, m) · rgb (N×3, 0~255) — 점 번호는 1 부터, 어느 사진에서 봤는지(track)는 쓰지 않는다"""
    xyz = np.asarray(xyz, np.float64); rec = np.zeros(len(xyz), _POINT)
    rec["id"] = np.arange(1, len(xyz) + 1); rec["xyz"] = xyz; rec["rgb"] = np.clip(np.asarray(rgb), 0, 255).astype(np.uint8); rec["err"] = err
    with open(path, "wb") as f:
        f.write(struct.pack("<Q", len(xyz))); f.write(rec.tobytes())


def read_cameras_bin(path):
    out = {}
    with open(path, "rb") as f:
        for _ in range(struct.unpack("<Q", f.read(8))[0]):
            cid, model, w, h = struct.unpack("<iiQQ", f.read(24)); n = CAMERA_MODELS[model][1]
            out[cid] = dict(model=CAMERA_MODELS[model][0], width=w, height=h, params=np.array(struct.unpack(f"<{n}d", f.read(8 * n))))
    return out


def read_images_bin(path):
    out = {}
    with open(path, "rb") as f:
        for _ in range(struct.unpack("<Q", f.read(8))[0]):
            v = struct.unpack("<I4d3dI", f.read(64)); name = b""
            while (c := f.read(1)) != b"\x00":
                name += c
            n2d = struct.unpack("<Q", f.read(8))[0]; f.seek(24 * n2d, 1)
            out[v[0]] = dict(qvec=np.array(v[1:5]), tvec=np.array(v[5:8]), camera_id=v[8], name=name.decode("utf-8"))
    return out


def read_points3d_bin(path):
    """track 이 없는(이 파일이 쓴) 점 파일만 한 번에 읽는다 → (xyz, rgb)"""
    with open(path, "rb") as f:
        n = struct.unpack("<Q", f.read(8))[0]; rec = np.frombuffer(f.read(), _POINT)
    assert len(rec) == n and not rec["track"].any(), "track 이 있는 points3D.bin 은 COLMAP 의 read_write_model.py 로 읽을 것"
    return rec["xyz"].copy(), rec["rgb"].copy()


if __name__ == "__main__":                                   # 자가 점검: 회전 ↔ 사원수 왕복
    rng = np.random.default_rng(0); worst = 0.0
    for _ in range(2000):
        A = np.linalg.qr(rng.normal(size=(3, 3)))[0]; A *= np.sign(np.linalg.det(A)); T = np.eye(4); T[:3, :3] = A; T[:3, 3] = rng.normal(size=3)
        worst = max(worst, float(np.abs(colmap_to_c2w(*c2w_to_colmap(T)) - T).max()))
    print("왕복 오차 최대", worst); assert worst < 1e-9 and _POINT.itemsize == 51
