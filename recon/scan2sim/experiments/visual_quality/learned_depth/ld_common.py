"""사진으로 깊이 다시 만들기(사용자가 고른 A) — 공통: 깊이 추정 모델(Depth Anything V2 작은 판, ONNX)을 OpenVINO 로 이 PC 의 NPU · GPU 에서 돌리고, 사진마다 LiDAR 깊이에 맞춤.
모델: Hugging Face onnx-community/depth-anything-v2-small (Apache-2.0) 을 Documents/scan2sim_captures/models/ 에 받아 둠(저장소에 넣지 않음). 경로는 환경 변수 S2S_DA2 로 바꿀 수 있음.
모델의 출력은 '상대 역깊이'(멀수록 작고, 크기 · 기준이 사진마다 다름) → 사진마다 LiDAR 깊이(신뢰도 2 인 화소)로 1/깊이 = a · 출력 + b 를 맞춰 미터 깊이로 바꿈."""
import os, numpy as np, cv2
MODEL = os.environ.get("S2S_DA2", os.path.join(os.path.expanduser("~"), "Documents", "scan2sim_captures", "models", "depth_anything_v2_small", "model.onnx"))
W, H = 700, 518                       # 14 의 배수 · 영상(4:3) 비율. 518×392 보다 2배 느리지만(NPU 39 ms) 가는 것이 더 살아남음
MEAN, STD = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)


def compile_models(devices=("NPU", "GPU")):
    import openvino as ov
    core = ov.Core(); core.set_property({"CACHE_DIR": os.path.join(os.path.dirname(MODEL), "ov_cache")})      # 한 번 만든 것을 저장 → 다음부터 준비 시간 거의 0
    out = []
    for d in devices:
        if d not in core.available_devices: continue
        m = core.read_model(MODEL); m.reshape({m.inputs[0].any_name: [1, 3, H, W]}); out.append((d, core.compile_model(m, d, {"PERFORMANCE_HINT": "THROUGHPUT"})))
    return out


def prep(rgb):
    return ((cv2.resize(rgb, (W, H), interpolation=cv2.INTER_AREA).astype(np.float32) / 255.0 - MEAN) / STD).transpose(2, 0, 1)[None]


def align(pred, lidar, conf=None, robust=3):
    """pred (H, W) 상대 역깊이, lidar (h, w) 미터 깊이 → 미터 깊이 (H, W), 맞춘 값 (a, b, 쓴 화소 수, 가운데 상대 오차).
    LiDAR 를 pred 크기로 늘리지 않고 pred 를 LiDAR 크기로 줄여 짝지음. 튀는 화소는 robust 번 다시 맞추며 뺌."""
    p = cv2.resize(pred, (lidar.shape[1], lidar.shape[0]), interpolation=cv2.INTER_AREA); ok = (lidar > 0.15) & (lidar < 6.0)
    if conf is not None: ok &= conf >= 2
    x, y = p[ok].astype(np.float64), 1.0 / lidar[ok].astype(np.float64); keep = np.ones(len(x), bool); a, b = 1.0, 0.0
    for _ in range(robust):
        if keep.sum() < 200: break
        A = np.c_[x[keep], np.ones(keep.sum())]; a, b = np.linalg.lstsq(A, y[keep], rcond=None)[0]; r = np.abs(1.0 / np.maximum(a * x + b, 1e-3) - 1.0 / y) * y; keep = r < max(0.05, 2.5 * np.median(r[keep]))
    inv = a * pred + b; D = np.where(inv > 1e-3, 1.0 / np.maximum(inv, 1e-3), 0.0).astype(np.float32); rel = float(np.median(np.abs(1.0 / np.maximum(a * x + b, 1e-3) * y - 1))) if len(x) else np.nan
    return D, (float(a), float(b), int(keep.sum()), rel)
