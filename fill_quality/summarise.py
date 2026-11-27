#!/usr/bin/env python3
"""Per-method summary of results/runs.csv as a Markdown table (for README / pitch).

  python fill_quality/summarise.py                 # print
  python fill_quality/summarise.py --out results/summary.md --exclude test
"""
import argparse
import csv
import statistics as st
from collections import defaultdict

import fq_common as fq

METRICS = [("fill_pct", "Fill %", 1), ("max_gap_mm", "Max gap (mm)", 1),
           ("mean_gap_mm", "Mean gap (mm)", 1), ("flush_mean_mm", "Flush (mm)", 1),
           ("flush_std_mm", "Flush σ (mm)", 1)]


def ms(xs, nd):
    xs = [x for x in xs if x == x]  # drop NaN
    if not xs:
        return "–"
    sd = st.stdev(xs) if len(xs) > 1 else 0.0
    return f"{st.mean(xs):.{nd}f} ± {sd:.{nd}f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--exclude", nargs="*", default=["test"], help="methods to leave out")
    a = ap.parse_args()
    cfg = fq.load_task_cfg()["fill_quality"]
    rows = list(csv.DictReader(fq.repo_path(a.csv or cfg["runs_csv"]).open()))
    by = defaultdict(list)
    for r in rows:
        if r["method"] not in a.exclude:
            by[r["method"]].append(r)
    thr = cfg["success"]
    lines = [f"Success = fill ≥ {thr['min_fill_pct']}%, max edge gap ≤ {thr['max_gap_mm']} mm, "
             f"|flush| ≤ {thr['max_abs_flush_mm']} mm.", "",
             "| Method | Runs | Success | " + " | ".join(h for _, h, _ in METRICS) + " |",
             "|---|---|---|" + "---|" * len(METRICS)]
    order = sorted(by, key=lambda m: ["policy", "replay", "human"].index(m) if m in ["policy", "replay", "human"] else 9)
    for meth in order:
        rs = by[meth]
        n_ok = sum(r["success"] == "True" for r in rs)
        cells = [ms([float(r[k]) for r in rs], nd) for k, _, nd in METRICS]
        lines.append(f"| {meth} | {len(rs)} | {n_ok}/{len(rs)} ({100 * n_ok / len(rs):.0f}%) | " + " | ".join(cells) + " |")
    md = "\n".join(lines)
    print(md)
    if a.out:
        fq.repo_path(a.out).write_text(md + "\n")


if __name__ == "__main__":
    main()
