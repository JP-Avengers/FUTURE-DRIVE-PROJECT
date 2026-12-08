"""SAM(물체 오려내기, ViT-B · Hugging Face Xenova/sam-vit-base ONNX, Apache-2.0)을 OpenVINO 로 이 PC 에서 돌림.
모델은 Documents/scan2sim_captures/models/sam_vit_base/ (저장소에 안 넣음, 환경 변수 S2S_SAM 으로 바꿈). 인코더(무거움) = GPU 또는 NPU, 디코더(가벼움) = CPU.
사진(1920×1440 RGB) → 긴 변 1024 로 줄이고 아래를 채워 1024×1024 → 인코더 한 번 → 점 힌트(사진 화소 자리, 1 = 이것, 0 = 아님)마다 디코더 → 마스크 3개(작은 것 ~ 큰 것) + 점수."""
import os, numpy as np, cv2
MD = os.environ.get("S2S_SAM", os.path.join(os.path.expanduser("~"), "Documents", "scan2sim_captures", "models", "sam_vit_base"))
MEAN, STD = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)


class Sam:
    def __init__(self, enc_dev="GPU"):
        import openvino as ov
        core = ov.Core(); core.set_property({"CACHE_DIR": os.path.join(MD, "ov_cache")})
        e = core.read_model(os.path.join(MD, "vision_encoder.onnx")); e.reshape({"pixel_values": [1, 3, 1024, 1024]}); self.enc = core.compile_model(e, enc_dev)
        self.dec = core.compile_model(core.read_model(os.path.join(MD, "prompt_encoder_mask_decoder.onnx")), "CPU")

    def embed(self, rgb):
        h, w = rgb.shape[:2]; s = 1024 / max(h, w); im = cv2.resize(rgb, (int(round(w * s)), int(round(h * s))), interpolation=cv2.INTER_LINEAR).astype(np.float32) / 255.0
        x = np.zeros((1024, 1024, 3), np.float32); x[:im.shape[0], :im.shape[1]] = (im - MEAN) / STD; r = self.enc(x.transpose(2, 0, 1)[None])
        return dict(emb=r["image_embeddings"], pos=r["image_positional_embeddings"], s=s, hw=(h, w), rhw=im.shape[:2])

    def masks(self, E, pts, labels):
        """pts (N, 2) 사진 화소 · labels (N,) 1/0 → (마스크 3장 bool (3, h, w), 점수 3)"""
        p = (np.asarray(pts, np.float32) * E["s"])[None, None]; l = np.asarray(labels, np.int64)[None, None]
        r = self.dec({"input_points": p, "input_labels": l, "image_embeddings": E["emb"], "image_positional_embeddings": E["pos"]}); m = r["pred_masks"][0, 0]; sc = r["iou_scores"][0, 0]
        rh, rw = E["rhw"]; h, w = E["hw"]; out = []
        for k in range(m.shape[0]):
            big = cv2.resize(m[k], (1024, 1024), interpolation=cv2.INTER_LINEAR)[:rh, :rw]; out.append(cv2.resize(big, (w, h), interpolation=cv2.INTER_LINEAR) > 0)
        return np.stack(out), np.asarray(sc)
