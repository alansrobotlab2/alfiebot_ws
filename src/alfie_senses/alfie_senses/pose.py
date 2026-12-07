"""
ViTPose pre- and post-processing without transformers' image processor
(~45 ms a frame there, ~2 ms here; matches it to a pixel or two).

A person box is grown by 1.25 to the model's 3:4 aspect, cut out with one
affine warp to 192x256 and normalized (ImageNet mean/std); each joint's
64x48 heatmap peak, refined a quarter pixel toward the higher neighbour,
maps back to image pixels.
"""
import cv2
import numpy as np

IN_W, IN_H = 192, 256
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)
PAD = 1.25


def region(box_px):
    """(cx, cy, w, h) of the crop for a pixel box (x0, y0, x1, y1)."""
    x0, y0, x1, y1 = box_px
    cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
    w, h = max(x1 - x0, 1.0), max(y1 - y0, 1.0)
    aspect = IN_W / IN_H
    if w > aspect * h:
        h = w / aspect
    else:
        w = h * aspect
    return cx, cy, w * PAD, h * PAD


def crops(rgb, boxes_px):
    """(N, 3, 256, 192) float32 model input and the regions used."""
    out, regs = [], []
    for b in boxes_px:
        cx, cy, w, h = region(b)
        sx, sy = IN_W / w, IN_H / h
        m = np.array([[sx, 0, -(cx - w / 2) * sx], [0, sy, -(cy - h / 2) * sy]], np.float32)
        patch = cv2.warpAffine(rgb, m, (IN_W, IN_H), flags=cv2.INTER_LINEAR,
                               borderMode=cv2.BORDER_CONSTANT)
        x = (patch.astype(np.float32) / 255.0 - MEAN) / STD
        out.append(x.transpose(2, 0, 1))
        regs.append((cx, cy, w, h))
    return np.stack(out) if out else np.zeros((0, 3, IN_H, IN_W), np.float32), regs


def decode(heatmaps, regs):
    """Heatmaps (N, 17, 64, 48) -> [(17, 3) pixel x, y, score] per person."""
    n, k, hh, hw = heatmaps.shape
    res = []
    for i in range(n):
        cx, cy, w, h = regs[i]
        kp = np.zeros((k, 3), np.float32)
        for j in range(k):
            hm = heatmaps[i, j]
            idx = int(np.argmax(hm))
            py, px = divmod(idx, hw)
            fx, fy = float(px), float(py)
            if 0 < px < hw - 1:
                fx += 0.25 * np.sign(hm[py, px + 1] - hm[py, px - 1])
            if 0 < py < hh - 1:
                fy += 0.25 * np.sign(hm[py + 1, px] - hm[py - 1, px])
            kp[j, 0] = cx - w / 2 + fx / hw * w
            kp[j, 1] = cy - h / 2 + fy / hh * h
            kp[j, 2] = float(hm[py, px])
        res.append(kp)
    return res
