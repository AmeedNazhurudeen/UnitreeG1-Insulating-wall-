#!/usr/bin/env python3
"""One-time calibration per camera setup: bay corners + stud-top plane -> calib.yaml.

Corners are clicked in order TL, TR, BR, BL (inner edges of the bay, at stud-top level),
or passed with --corners. The stud plane is fitted by RANSAC to depth in a ring just
outside the bay polygon (the stud / plate tops), so keep the frame around the bay visible.

Calibrate with the bay EMPTY (or at least with the frame tops unobstructed).

  # live RealSense
  python fill_quality/calibrate_bay.py --live --bay-width-mm 625 --bay-length-mm 1250
  # from files
  python fill_quality/calibrate_bay.py --rgb f_rgb.png --depth f_depth_mm.npy \
      --intrinsics f_intrinsics.json --bay-width-mm 625 --bay-length-mm 1250
  # headless
  ... --corners "102,80;530,84;528,690;98,686"
"""
import argparse
import datetime as dt
import sys

import cv2
import numpy as np
import yaml

import fq_common as fq


def click_corners(bgr):
    pts, names = [], ["TL", "TR", "BR", "BL"]
    win = "click bay corners TL,TR,BR,BL  (u=undo, enter=accept, q=abort)"

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((x, y))

    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, on_mouse)
    while True:
        img = bgr.copy()
        for i, p in enumerate(pts):
            cv2.circle(img, p, 6, (0, 0, 255), -1)
            cv2.putText(img, names[i], (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        if len(pts) > 1:
            cv2.polylines(img, [np.int32(pts)], len(pts) == 4, (0, 255, 0), 2)
        msg = f"next: {names[len(pts)]}" if len(pts) < 4 else "ENTER to accept"
        cv2.putText(img, msg, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 0), 2)
        cv2.imshow(win, img)
        k = cv2.waitKey(30) & 0xFF
        if k == ord("u") and pts:
            pts.pop()
        elif k in (13, 10) and len(pts) == 4:
            break
        elif k == ord("q"):
            sys.exit("aborted")
    cv2.destroyAllWindows()
    return np.float32(pts)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--live", action="store_true", help="capture from RealSense")
    src.add_argument("--rgb", help="colour image file (aligned with --depth)")
    ap.add_argument("--depth", help=".npy or 16-bit png depth, aligned with --rgb")
    ap.add_argument("--depth-scale-mm", type=float, default=1.0, help="multiply depth file by this to get mm")
    ap.add_argument("--intrinsics", help="json {fx,fy,cx,cy}; optional but recommended for oblique cameras")
    ap.add_argument("--serial", help="RealSense serial (if several connected)")
    ap.add_argument("--corners", help='"x,y;x,y;x,y;x,y" in TL,TR,BR,BL order (skip clicking)')
    ap.add_argument("--bay-width-mm", type=float, required=True, help="clear width between studs (TL->TR)")
    ap.add_argument("--bay-length-mm", type=float, required=True, help="clear length of bay (TR->BR)")
    ap.add_argument("--ring-inner-px", type=int, default=6, help="skip this many px outside the corners (edge mixing)")
    ap.add_argument("--ring-outer-px", type=int, default=30, help="outer extent of the stud ring in px")
    ap.add_argument("--out", default=None, help="default: fill_quality.calib_file from configs/task.yaml")
    a = ap.parse_args()

    cfg = fq.load_task_cfg()
    out = fq.repo_path(a.out or cfg["fill_quality"]["calib_file"])

    if a.live:
        frame = fq.capture_realsense(a.serial)
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        fq.save_frame(frame, out.parent / "calib_frames", f"calib_{stamp}")
    else:
        if not a.depth:
            ap.error("--depth is required with --rgb")
        frame = fq.load_frame(a.rgb, a.depth, a.depth_scale_mm, a.intrinsics)

    if a.corners:
        corners = np.float32([[float(t) for t in p.split(",")] for p in a.corners.split(";")])
        assert corners.shape == (4, 2), "need exactly 4 corners"
    else:
        corners = click_corners(frame.bgr)

    ring = fq.ring_mask(frame.depth_mm.shape, corners, a.ring_inner_px, a.ring_outer_px)
    P, _ = fq.points(frame.depth_mm, frame.intrinsics, ring)
    n, d, rms, inlier_frac = fq.fit_plane_ransac(P)
    print(f"stud plane: n={np.round(n, 4)}, d={d:.1f}, inlier RMS={rms:.2f} mm, inliers={inlier_frac:.0%} "
          f"({len(P)} pts, mode={'3D' if frame.intrinsics else 'uv-depth'})")
    if rms > 3.0 or inlier_frac < 0.6:
        print("WARNING: poor plane fit - check that the ring around the bay sees only stud tops "
              "(adjust --ring-inner-px/--ring-outer-px or corners).")

    # sanity: empty bay should be well below the plane
    h = fq.height_below_plane(frame.depth_mm, frame.intrinsics, n, d)
    poly = np.zeros(h.shape, np.uint8)
    cv2.fillPoly(poly, [corners.astype(np.int32)], 1)
    inside = h[(poly > 0) & np.isfinite(h)]
    if inside.size:
        print(f"inside bay: median {np.median(inside):.0f} mm below stud plane (expect ~stud depth if empty)")

    calib = {
        "created": dt.datetime.now().isoformat(timespec="seconds"),
        "image_size_wh": [int(frame.bgr.shape[1]), int(frame.bgr.shape[0])],
        "corners_px": corners.round(1).tolist(),
        "bay_width_mm": a.bay_width_mm,
        "bay_length_mm": a.bay_length_mm,
        "intrinsics": frame.intrinsics,
        "depth_scale_mm": a.depth_scale_mm,
        "plane": {"n": [float(x) for x in n], "d": d, "rms_mm": rms, "inlier_frac": inlier_frac,
                  "mode": "3d" if frame.intrinsics else "uv_depth"},
        "ring_px": [a.ring_inner_px, a.ring_outer_px],
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(calib, sort_keys=False))

    prev = frame.bgr.copy()
    prev[ring] = (0.5 * prev[ring] + [0, 127, 127]).astype(np.uint8)
    cv2.polylines(prev, [corners.astype(np.int32)], True, (0, 255, 0), 2)
    cv2.imwrite(str(out.with_suffix(".png")), prev)
    print(f"saved {out} and {out.with_suffix('.png')}")


if __name__ == "__main__":
    main()
