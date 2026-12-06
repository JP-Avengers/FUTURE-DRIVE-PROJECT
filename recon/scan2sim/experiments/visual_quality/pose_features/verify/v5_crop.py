import cv2, numpy as np
im = cv2.imread(r"<SCRATCH>/vt2/pose_features/out_lab/compare.png")
def trip(row, x0, x1, y0, y1, name, s=2):
    r = im[row * 600:(row + 1) * 600]; parts = [cv2.resize(r[y0:y1, i * 800 + x0:i * 800 + x1], None, fx=s, fy=s, interpolation=cv2.INTER_CUBIC) for i in range(3)]
    cv2.imwrite(name, np.hstack([np.pad(p, ((0, 0), (0, 6), (0, 0))) for p in parts]), [cv2.IMWRITE_JPEG_QUALITY, 92])
trip(2, 480, 800, 150, 600, "crop_0_right.jpg")       # view 0 right part
trip(0, 200, 800, 0, 330, "crop_79_top.jpg", 1.5)     # view 79 table top
trip(4, 450, 800, 250, 600, "crop_1776_mirror.jpg")
trip(1, 300, 800, 200, 600, "crop_1446_desk.jpg")
