#!/usr/bin/env python3
"""Score one insulation run from a top-down RGB-D frame of the calibrated bay.

  python fill_quality/measure.py --live --method policy --notes "trial 3"
  python fill_quality/measure.py --rgb x_rgb.png --depth x_depth_mm.npy --method replay
  python fill_quality/measure.py ... --no-log --show      # try it without writing to runs.csv

Writes one row to results/runs.csv and an overlay to results/overlays/<run_id>.png.
Thresholds / segmentation parameters live in configs/task.yaml (fill_quality.*).
"""
import argparse
import csv
import datetime as dt
import json

import cv2
import numpy as np

import fq_common as fq

EDGES = ("top", "right", "bottom", "left")  # top = TL->TR edge in the rectified image
CSV_FIELDS = ["timestamp", "run_id", "method", "success", "fill_pct", "gap_pct", "sunken_pct",
              "max_gap_mm", "mean_gap_mm"] + [f"gap_{e}_max_mm" for e in EDGES] + \
             [f"gap_{e}_mean_mm" for e in EDGES] + \
             ["flush_mean_mm", "flush_std_mm", "flush_min_mm", "flush_max_mm",
              "rgb", "depth", "overlay", "notes"]


def edge_gaps(gap: np.ndarray, band_px: int, px_per_mm: float) -> dict:
    """For every position along each edge, length of the run of gap pixels starting at the edge
    and going inward (capped at band_px). Returns per-edge max/mean in mm.
    Positions within band_px of a corner are left out of that edge's statistics, so a gap
    along the right edge isn't also reported on top/bottom (they're still drawn and still
    count towards fill_pct)."""
    views = {
        "top": gap[:band_px, :],                # rows inward, cols along
        "bottom": gap[::-1][:band_px, :],
        "left": gap[:, :band_px].T,
        "right": gap[:, ::-1][:, :band_px].T,
    }
    out = {}
    for e, v in views.items():
        # first non-gap index along axis 0; if all gap -> band_px
        not_gap = ~v
        first = np.where(not_gap.any(0), not_gap.argmax(0), v.shape[0])
        mm = first / px_per_mm
        core = mm[band_px:-band_px] if mm.size > 3 * band_px else mm
        out[e] = (float(core.max()), float(core.mean()), first)
    return out


def segment(rect_bgr, rect_h, fqc):
    valid = np.isfinite(rect_h)
    h = np.where(valid, rect_h, np.inf)
    depth_ins = valid & (h <= fqc["insulation_max_depth_mm"])
    depth_gap = valid & (h >= fqc["gap_min_depth_mm"])
    if fqc.get("use_color", True):
        lo, hi = fqc["hsv_ranges"][fqc["material"]]
        hsv = cv2.cvtColor(rect_bgr, cv2.COLOR_BGR2HSV)
        color = cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8)) > 0
        # depth is primary; colour only decides where depth is missing
        ins = depth_ins | (~valid & color)
        gap = depth_gap | (~valid & ~color)
    else:
        ins, gap = depth_ins, depth_gap | ~valid
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    ins = cv2.morphologyEx(cv2.morphologyEx(ins.astype(np.uint8), cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k) > 0
    gap = gap & ~ins
    sunken = ~ins & ~gap
    return ins, gap, sunken, valid


def draw_overlay(frame, calib, rect_bgr, ins, gap, sunken, flush, edges, band_px, m):
    o = rect_bgr.copy()
    for mask, col, a in ((gap, (0, 0, 255), 0.6), (sunken, (0, 165, 255), 0.5), (ins, (0, 200, 0), 0.15)):
        o[mask] = ((1 - a) * o[mask] + a * np.array(col)).astype(np.uint8)
    H, W = o.shape[:2]
    for e, (mx, mean, first) in edges.items():
        col = (0, 0, 255) if mx > m["thr"]["max_gap_mm"] else (0, 255, 0)
        if e == "top":
            pts = np.stack([np.arange(W), first], 1)
        elif e == "bottom":
            pts = np.stack([np.arange(W), H - 1 - first], 1)
        elif e == "left":
            pts = np.stack([first, np.arange(H)], 1)
        else:
            pts = np.stack([W - 1 - first, np.arange(H)], 1)
        cv2.polylines(o, [pts.astype(np.int32)], False, col, 1)
    cv2.rectangle(o, (0, 0), (W - 1, H - 1), (255, 255, 255), 1)

    # flush heat-map (-30..+30 mm)
    f = np.clip((np.nan_to_num(flush, nan=0) + 30) / 60 * 255, 0, 255).astype(np.uint8)
    heat = cv2.applyColorMap(f, cv2.COLORMAP_JET)
    heat[~ins] = (40, 40, 40)

    # original with polygon, scaled to the same height
    src = frame.bgr.copy()
    cv2.polylines(src, [calib["corners"].astype(np.int32)], True, (0, 255, 0), 3)
    s = H / src.shape[0]
    src = cv2.resize(src, (int(src.shape[1] * s), H))

    panel = np.hstack([src, o, heat])
    bar = np.zeros((150, panel.shape[1], 3), np.uint8)
    ok = m["success"]
    lines = [
        f"{m['run_id']}  [{m['method']}]  {'SUCCESS' if ok else 'FAIL'}",
        f"fill {m['fill_pct']:.1f}%  (gap {m['gap_pct']:.1f}%, sunken {m['sunken_pct']:.1f}%)   "
        f"max gap {m['max_gap_mm']:.1f} mm  mean gap {m['mean_gap_mm']:.1f} mm",
        f"flush {m['flush_mean_mm']:+.1f} +/- {m['flush_std_mm']:.1f} mm   "
        + "  ".join(f"{e}:{edges[e][0]:.0f}" for e in EDGES) + " mm",
        "red=gap  orange=sunken  green=insulation | right: flush -30..+30 mm (blue=sunken, red=proud)",
    ]
    for i, t in enumerate(lines):
        cv2.putText(bar, t, (10, 32 + i * 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    ((0, 255, 0) if ok else (0, 0, 255)) if i == 0 else (255, 255, 255), 2)
    return np.vstack([panel, bar])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--live", action="store_true")
    src.add_argument("--rgb")
    ap.add_argument("--depth")
    ap.add_argument("--depth-scale-mm", type=float, default=None, help="default: value stored in calib")
    ap.add_argument("--intrinsics", help="json {fx,fy,cx,cy}; default: intrinsics stored in calib")
    ap.add_argument("--serial")
    ap.add_argument("--method", required=True, choices=["policy", "replay", "human", "test"])
    ap.add_argument("--run-id", default=None)
    ap.add_argument("--notes", default="")
    ap.add_argument("--calib", default=None)
    ap.add_argument("--no-log", action="store_true", help="don't append to runs.csv")
    ap.add_argument("--show", action="store_true")
    a = ap.parse_args()

    cfg = fq.load_task_cfg()
    fqc = cfg["fill_quality"]
    calib = fq.load_calib(fq.repo_path(a.calib or fqc["calib_file"]))
    now = dt.datetime.now()
    run_id = a.run_id or f"{a.method}_{now:%Y%m%d_%H%M%S}"
    overlay_dir = fq.repo_path(fqc["overlay_dir"])

    if a.live:
        frame = fq.capture_realsense(a.serial)
        rgb_p, d_p = fq.save_frame(frame, overlay_dir.parent / "frames", run_id)
    else:
        if not a.depth:
            ap.error("--depth is required with --rgb")
        scale = a.depth_scale_mm if a.depth_scale_mm is not None else calib.get("depth_scale_mm", 1.0)
        frame = fq.load_frame(a.rgb, a.depth, scale, a.intrinsics)
        rgb_p, d_p = a.rgb, a.depth
    if frame.intrinsics is None:
        frame.intrinsics = calib.get("intrinsics")
    if (calib["plane"]["mode"] == "3d") != bool(frame.intrinsics):
        raise SystemExit("calib and frame disagree on intrinsics (3D vs uv-depth); recalibrate or pass --intrinsics")
    if list(frame.bgr.shape[1::-1]) != calib["image_size_wh"]:
        raise SystemExit(f"frame size {frame.bgr.shape[1::-1]} != calib {calib['image_size_wh']}")

    ppm = float(fqc["rectified_px_per_mm"])
    Hm, (W, L) = fq.rectify_homography(calib["corners"], calib["bay_width_mm"], calib["bay_length_mm"], ppm)
    h = fq.height_below_plane(frame.depth_mm, frame.intrinsics, calib["plane"]["n"], calib["plane"]["d"])
    rect_bgr = cv2.warpPerspective(frame.bgr, Hm, (W, L), flags=cv2.INTER_LINEAR)
    rect_h = cv2.warpPerspective(h, Hm, (W, L), flags=cv2.INTER_NEAREST,
                                 borderMode=cv2.BORDER_CONSTANT, borderValue=float("nan"))

    ins, gap, sunken, valid = segment(rect_bgr, rect_h, fqc)
    band = max(1, int(round(fqc["edge_band_mm"] * ppm)))
    edges = edge_gaps(~ins, band, ppm)

    flush = -rect_h
    margin = max(1, int(round(5 * ppm)))
    core = np.zeros_like(ins)
    core[margin:-margin, margin:-margin] = True
    fvals = flush[ins & valid & core]
    if fvals.size == 0:
        fvals = np.array([np.nan])

    thr = fqc["success"]
    m = {
        "timestamp": now.isoformat(timespec="seconds"), "run_id": run_id, "method": a.method,
        "fill_pct": 100 * ins.mean(), "gap_pct": 100 * gap.mean(), "sunken_pct": 100 * sunken.mean(),
        "max_gap_mm": max(v[0] for v in edges.values()),
        "mean_gap_mm": float(np.mean([v[1] for v in edges.values()])),
        "flush_mean_mm": float(np.nanmean(fvals)), "flush_std_mm": float(np.nanstd(fvals)),
        "flush_min_mm": float(np.nanmin(fvals)), "flush_max_mm": float(np.nanmax(fvals)),
        "thr": thr,
    }
    for e in EDGES:
        m[f"gap_{e}_max_mm"], m[f"gap_{e}_mean_mm"] = edges[e][0], edges[e][1]
    m["success"] = bool(m["fill_pct"] >= thr["min_fill_pct"] and m["max_gap_mm"] <= thr["max_gap_mm"]
                        and abs(m["flush_mean_mm"]) <= thr["max_abs_flush_mm"])

    overlay = draw_overlay(frame, calib, rect_bgr, ins, gap, sunken, flush, edges, band, m)
    overlay_dir.mkdir(parents=True, exist_ok=True)
    ov_p = overlay_dir / f"{run_id}.png"
    cv2.imwrite(str(ov_p), overlay)

    row = {k: (round(v, 2) if isinstance(v, float) else v) for k, v in m.items() if k in CSV_FIELDS}
    row.update(rgb=str(rgb_p), depth=str(d_p), overlay=str(ov_p.relative_to(fq.REPO)), notes=a.notes)
    print(json.dumps({k: row[k] for k in CSV_FIELDS[:14] + ["flush_mean_mm", "flush_std_mm"]}, indent=1))
    print(f"overlay: {ov_p}")

    if not a.no_log:
        csv_p = fq.repo_path(fqc["runs_csv"])
        new = not csv_p.exists() or csv_p.stat().st_size == 0
        with csv_p.open("a", newline="") as fh:
            w = csv.DictWriter(fh, CSV_FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)
        print(f"logged to {csv_p}")

    if a.show:
        cv2.imshow(run_id, overlay)
        cv2.waitKey(0)


if __name__ == "__main__":
    main()
