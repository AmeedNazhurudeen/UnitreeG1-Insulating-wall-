# Fill-quality measurement

Scores how well one bay is insulated from a single top-down RGB-D frame. Every robot or human run gets one row in `results/runs.csv` and an overlay image in `results/overlays/`.

**Environment:** `conda activate realsense-capture` (it has numpy, OpenCV with GUI, pyrealsense2 and pyyaml). Offline scoring of saved frames also works in `unitree_lerobot`, but its OpenCV is headless, so it can't do click calibration or `--show`.

## How it works

1. **Calibration (`calibrate_bay.py`, once per camera pose).** Click the 4 inner bay corners (TL, TR, BR, BL), or pass them with `--corners`. The script then fits a plane by RANSAC to the depth of a ring of pixels just outside the bay, where the stud and plate tops are, and saves `calib.yaml` plus a preview image. If camera intrinsics are known, the fit is in 3-D and works for oblique cameras. Calibrate with the bay **empty**.
2. **Rectify.** A homography warps the bay to a metric top-down image (`rectified_px_per_mm`).
3. **Segment.** For every pixel, take the height relative to the stud plane:
   - ≤ `insulation_max_depth_mm` below it → insulation
   - ≥ `gap_min_depth_mm` below it → gap
   - between the two → sunken

   Depth is the main signal. The HSV colour mask only decides pixels where depth is missing, because wood fibre and timber look alike.
4. **Metrics.**
   | Field | Meaning |
   |---|---|
   | `fill_pct` | % of bay area classed as insulation |
   | `gap_pct`, `sunken_pct` | % definite gap and % under-filled |
   | `gap_<edge>_max_mm` / `_mean_mm` | Gap width going inward from each edge (top = TL→TR). Positions within `edge_band_mm` of a corner are left out of that edge's statistics. Capped at `edge_band_mm`. |
   | `max_gap_mm`, `mean_gap_mm` | Over all 4 edges |
   | `flush_mean_mm`, `flush_std_mm`, `flush_min_mm`, `flush_max_mm` | Insulation surface relative to the stud tops (+ = proud, − = sunken), with a 5 mm margin at the edges excluded |
   | `success` | `fill_pct ≥ min_fill_pct`, `max_gap_mm ≤ max_gap_mm` and `abs(flush_mean_mm) ≤ max_abs_flush_mm` (thresholds in `configs/task.yaml`) |
5. **Summarise.** `summarise.py` prints a Markdown table per method: success rate, then mean ± std of each metric.

## Usage

```bash
# once per camera setup (bay empty, frame around the bay visible)
python fill_quality/calibrate_bay.py --live --bay-width-mm 1210 --bay-length-mm 518   # event element: 121 x 51.8 cm clear

# after every trial
python fill_quality/measure.py --live --method policy --notes "trial 3, batt slightly rotated"
python fill_quality/measure.py --live --method replay
python fill_quality/measure.py --live --method human

# from saved frames (depth .npy or 16-bit png; --depth-scale-mm 1000 if depth is in metres)
python fill_quality/measure.py --rgb f_rgb.png --depth f_depth_mm.npy --intrinsics f_intrinsics.json --method policy

python fill_quality/summarise.py --out results/summary.md
```

Live captures are saved to `results/frames/` so any run can be re-scored later with different thresholds.

### Testing without a camera

```bash
python fill_quality/make_synthetic.py --out /tmp/fq_test          # prints the corner string
python fill_quality/calibrate_bay.py --rgb /tmp/fq_test/empty_rgb.png --depth /tmp/fq_test/empty_depth_mm.npy \
    --intrinsics /tmp/fq_test/empty_intrinsics.json --corners "362,50;916,47;903,670;349,668" \
    --bay-width-mm 625 --bay-length-mm 700 --out /tmp/fq_test/calib.yaml
python fill_quality/measure.py --rgb /tmp/fq_test/gappy_rgb.png --depth /tmp/fq_test/gappy_depth_mm.npy \
    --method test --calib /tmp/fq_test/calib.yaml --no-log
```
Expected results: `good` succeeds; `gappy` fails with a right-edge gap of about 40 mm and fill of about 93 %; `sunken` fails with flush of about −25 mm.

## On-site checklist
- Put a **dark board** under the mock-up so gaps show up clearly in colour.
- Mount the camera rigidly. If it moves, recalibrate.
- Check `calib.png`: the yellow ring must lie on the timber only. Also check the reported plane RMS (aim for under 3 mm).
- Tune `insulation_max_depth_mm` and `gap_min_depth_mm` once against a hand-filled bay, then **freeze them** before scoring any trials.
- Mineral wool is fuzzy and can give noisy depth. If needed, increase `n_avg` in `capture_realsense`.
