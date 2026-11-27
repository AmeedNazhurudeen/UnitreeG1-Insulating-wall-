"""Shared I/O and geometry for calibrate_bay.py / measure.py.

Conventions
-----------
* Images are BGR uint8 (OpenCV). Depth is float32 millimetres, NaN where invalid.
* Bay corners are ordered TL, TR, BR, BL in the image. "Width" = TL->TR edge, "length" = TR->BR edge.
* Stud plane: fitted to depth on the timber frame around the bay.
  height_below_plane_mm > 0 means deeper than the stud tops (into the bay),
  flush_mm = -height_below_plane_mm, so flush > 0 = insulation proud of studs, < 0 = sunken.
* If camera intrinsics are known the plane is fitted in 3-D (correct for oblique cameras);
  otherwise in (u, v, depth) space, which is fine for a camera looking roughly straight down.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO = Path(__file__).resolve().parent.parent


def load_task_cfg(path: Path | None = None) -> dict:
    return yaml.safe_load((path or REPO / "configs" / "task.yaml").read_text())


def repo_path(p: str | Path) -> Path:
    p = Path(p).expanduser()
    return p if p.is_absolute() else REPO / p


# ----------------------------------------------------------------------------- frames
@dataclass
class Frame:
    bgr: np.ndarray
    depth_mm: np.ndarray                 # float32, NaN = invalid, same HxW as bgr
    intrinsics: dict | None = None       # {fx, fy, cx, cy} for the bgr/depth pixel grid


def load_frame(rgb: str, depth: str, depth_scale_mm: float = 1.0, intrinsics: str | None = None) -> Frame:
    """rgb: any image file. depth: .npy (any dtype) or 16-bit PNG/TIFF. depth_scale_mm: units->mm
    (1.0 for RealSense uint16 in mm, 1000 for float metres)."""
    bgr = cv2.imread(rgb, cv2.IMREAD_COLOR)
    if bgr is None:
        raise FileNotFoundError(rgb)
    if depth.endswith(".npy"):
        d = np.load(depth)
    else:
        d = cv2.imread(depth, cv2.IMREAD_UNCHANGED)
        if d is None:
            raise FileNotFoundError(depth)
    d = d.astype(np.float32) * float(depth_scale_mm)
    d[~np.isfinite(d) | (d <= 0)] = np.nan
    if d.shape[:2] != bgr.shape[:2]:
        raise ValueError(f"depth {d.shape[:2]} and rgb {bgr.shape[:2]} must be aligned/same size")
    K = json.loads(Path(intrinsics).read_text()) if intrinsics else None
    return Frame(bgr, d, K)


def capture_realsense(serial: str | None = None, width=1280, height=720, fps=30,
                      warmup=30, n_avg=7) -> Frame:
    """Grab one colour frame + temporally-median-filtered depth, aligned to colour."""
    import pyrealsense2 as rs

    pipe, conf = rs.pipeline(), rs.config()
    if serial:
        conf.enable_device(serial)
    conf.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    conf.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
    prof = pipe.start(conf)
    try:
        scale_mm = prof.get_device().first_depth_sensor().get_depth_scale() * 1000.0
        align = rs.align(rs.stream.color)
        for _ in range(warmup):
            pipe.wait_for_frames()
        depths, bgr, K = [], None, None
        for _ in range(n_avg):
            fs = align.process(pipe.wait_for_frames())
            c, d = fs.get_color_frame(), fs.get_depth_frame()
            bgr = np.asanyarray(c.get_data()).copy()
            depths.append(np.asanyarray(d.get_data()).astype(np.float32) * scale_mm)
            i = c.profile.as_video_stream_profile().intrinsics
            K = {"fx": i.fx, "fy": i.fy, "cx": i.ppx, "cy": i.ppy}
    finally:
        pipe.stop()
    stack = np.stack(depths)
    stack[stack <= 0] = np.nan
    with np.errstate(all="ignore"):
        depth = np.nanmedian(stack, axis=0).astype(np.float32)
    return Frame(bgr, depth, K)


def save_frame(frame: Frame, out_dir: Path, stem: str) -> tuple[Path, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    rgb_p, d_p = out_dir / f"{stem}_rgb.png", out_dir / f"{stem}_depth_mm.npy"
    cv2.imwrite(str(rgb_p), frame.bgr)
    np.save(d_p, frame.depth_mm)
    if frame.intrinsics:
        (out_dir / f"{stem}_intrinsics.json").write_text(json.dumps(frame.intrinsics))
    return rgb_p, d_p


# ----------------------------------------------------------------------------- geometry
def points(depth_mm: np.ndarray, K: dict | None, mask: np.ndarray | None = None):
    """Return (N,3) points and their (v,u) indices for valid pixels in mask."""
    valid = np.isfinite(depth_mm)
    if mask is not None:
        valid &= mask
    v, u = np.nonzero(valid)
    z = depth_mm[v, u]
    if K:
        x = (u - K["cx"]) * z / K["fx"]
        y = (v - K["cy"]) * z / K["fy"]
        P = np.stack([x, y, z], 1)
    else:
        P = np.stack([u.astype(np.float32), v.astype(np.float32), z], 1)
    return P, (v, u)


def fit_plane_ransac(P: np.ndarray, iters=500, thresh_mm=4.0, seed=0):
    """Fit n.x + d = 0 (|n| = 1, oriented so the camera origin is on the positive side).
    In (u,v,z) mode the 'plane' is z = a u + b v + c expressed the same way."""
    if len(P) < 50:
        raise ValueError(f"only {len(P)} valid depth points on the stud ring; adjust corners/ring width")
    rng = np.random.default_rng(seed)
    best, best_inl = None, None
    for _ in range(iters):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        d = -n @ s[0]
        inl = np.abs(P @ n + d) < thresh_mm
        if best_inl is None or inl.sum() > best_inl.sum():
            best, best_inl = (n, d), inl
    # least-squares refine on inliers
    Q = P[best_inl]
    c = Q.mean(0)
    n = np.linalg.svd(Q - c, full_matrices=False)[2][-1]
    d = -n @ c
    if d < 0:  # orient towards camera (origin)
        n, d = -n, -d
    rms = float(np.sqrt(np.mean((Q @ n + d) ** 2)))
    return n, float(d), rms, float(best_inl.mean())


def height_below_plane(depth_mm: np.ndarray, K: dict | None, plane_n, plane_d) -> np.ndarray:
    """Per-pixel signed distance below the stud plane in mm (NaN where depth invalid)."""
    H, W = depth_mm.shape
    out = np.full((H, W), np.nan, np.float32)
    P, (v, u) = points(depth_mm, K)
    n = np.asarray(plane_n, np.float64)
    if K:
        out[v, u] = -(P @ n + plane_d)
    else:
        # (u,v,z) mode: distance along z only (n is not metric here)
        z_plane = -(n[0] * P[:, 0] + n[1] * P[:, 1] + plane_d) / n[2]
        out[v, u] = P[:, 2] - z_plane
    return out


def ring_mask(shape, corners: np.ndarray, inner_px: int, outer_px: int) -> np.ndarray:
    """Band of pixels just OUTSIDE the bay polygon: the stud / plate tops."""
    poly = np.zeros(shape[:2], np.uint8)
    cv2.fillPoly(poly, [corners.astype(np.int32)], 1)
    k = lambda r: cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
    outer = cv2.dilate(poly, k(outer_px))
    inner = cv2.dilate(poly, k(inner_px)) if inner_px > 0 else poly
    return (outer > 0) & ~(inner > 0)


def rectify_homography(corners: np.ndarray, width_mm: float, length_mm: float, px_per_mm: float):
    W, L = int(round(width_mm * px_per_mm)), int(round(length_mm * px_per_mm))
    dst = np.float32([[0, 0], [W - 1, 0], [W - 1, L - 1], [0, L - 1]])
    return cv2.getPerspectiveTransform(corners.astype(np.float32), dst), (W, L)


def load_calib(path: Path) -> dict:
    c = yaml.safe_load(path.read_text())
    c["corners"] = np.array(c["corners_px"], np.float32)
    return c
