#!/usr/bin/env python3
"""Generate synthetic top-down RGB-D frames of one bay to test calibrate_bay/measure without a camera.

  python fill_quality/make_synthetic.py --out /tmp/fq_test
writes empty_*, good_*, gappy_*, sunken_* (rgb png, depth_mm npy, intrinsics json).
Expected: good -> SUCCESS; gappy -> FAIL (40 mm gap on right edge); sunken -> FAIL (flush ~ -25 mm).
"""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np

W, H = 1280, 720
K = {"fx": 900.0, "fy": 900.0, "cx": W / 2, "cy": H / 2}
CAM_Z = 1000.0           # camera 1 m above stud tops
STUD_DEPTH = 200.0       # bay depth
BAY_W, BAY_L = 625.0, 700.0   # mm (length cropped to fit the view)


def world_to_px(x, y):
    return K["fx"] * x / CAM_Z + K["cx"], K["fy"] * y / CAM_Z + K["cy"]


def render(fill: str, rng):
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    x = (u - K["cx"]) * CAM_Z / K["fx"]
    y = (v - K["cy"]) * CAM_Z / K["fy"]
    in_bay = (np.abs(x) < BAY_W / 2) & (np.abs(y) < BAY_L / 2)
    depth = np.full((H, W), CAM_Z, np.float32)          # stud tops / frame everywhere else
    bgr = np.zeros((H, W, 3), np.uint8)
    bgr[:] = (90, 160, 205)                               # timber
    depth[in_bay] = CAM_Z + STUD_DEPTH                    # empty: dark board at bottom
    bgr[in_bay] = (30, 30, 30)
    if fill != "empty":
        ins = in_bay.copy()
        z = CAM_Z + 2.0                                   # nearly flush
        if fill == "gappy":
            ins &= x < BAY_W / 2 - 40                     # 40 mm gap on the right edge
            ins &= ~((x < -BAY_W / 2 + 60) & (y < -BAY_L / 2 + 60))  # missing corner
        if fill == "sunken":
            z = CAM_Z + 25.0
        depth[ins] = z + 3 * np.sin(x[ins] / 40) + rng.normal(0, 1.5, ins.sum())
        bgr[ins] = (60, 210, 225)                         # yellow mineral wool
    depth += rng.normal(0, 1.0, depth.shape).astype(np.float32)
    depth[rng.random(depth.shape) < 0.01] = 0             # dropouts
    bgr = np.clip(bgr.astype(np.int16) + rng.integers(-12, 12, bgr.shape), 0, 255).astype(np.uint8)
    # simulate a slightly oblique camera: small perspective warp (applied consistently to both)
    src = np.float32([[0, 0], [W, 0], [W, H], [0, H]])
    dst = np.float32([[15, 8], [W - 5, 0], [W - 20, H - 4], [0, H - 10]])
    M = cv2.getPerspectiveTransform(src, dst)
    bgr = cv2.warpPerspective(bgr, M, (W, H))
    depth = cv2.warpPerspective(depth, M, (W, H), flags=cv2.INTER_NEAREST)
    corners = np.float32([world_to_px(-BAY_W / 2, -BAY_L / 2), world_to_px(BAY_W / 2, -BAY_L / 2),
                          world_to_px(BAY_W / 2, BAY_L / 2), world_to_px(-BAY_W / 2, BAY_L / 2)])
    corners = cv2.perspectiveTransform(corners[None], M)[0]
    return bgr, np.round(depth).astype(np.uint16), corners


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(0)
    for name in ("empty", "good", "gappy", "sunken"):
        bgr, d, corners = render(name, rng)
        cv2.imwrite(str(out / f"{name}_rgb.png"), bgr)
        np.save(out / f"{name}_depth_mm.npy", d)
        (out / f"{name}_intrinsics.json").write_text(json.dumps(K))
    print("corners (TL;TR;BR;BL):", ";".join(f"{x:.0f},{y:.0f}" for x, y in corners))
    print(f"bay: {BAY_W} x {BAY_L} mm; files in {out}")


if __name__ == "__main__":
    main()
