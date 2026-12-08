"""깊이 그림에서 양옆이 뚫린(가는) 화소 — missing_thin.py 와 SAM 힌트가 같이 씀."""
import numpy as np


def thin_mask(D, R):
    """양옆이 뚫린 화소: 가로(왼 · 오) 또는 세로(위 · 아래) 양쪽 모두 R 화소 안에 15 cm 넘게 먼 화소가 있음. 책상 모서리 · 면 가장자리(한쪽만 뚫림)는 빠짐."""
    big = np.where(D > 0, D, 99.0).astype(np.float32); out = np.zeros(D.shape, bool)
    for ax in (0, 1):
        k = np.ones((1, R) if ax == 1 else (R, 1), np.uint8); far = big + 0.15
        a_ = np.zeros(D.shape, bool); b_ = np.zeros(D.shape, bool)
        for s_ in range(1, R + 1):
            sh = np.roll(big, s_, axis=ax); a_ |= sh > far
            sh = np.roll(big, -s_, axis=ax); b_ |= sh > far
        out |= a_ & b_
    return out & (D > 0)
