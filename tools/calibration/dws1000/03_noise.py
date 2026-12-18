#!/usr/bin/env python3
"""Step 3: noise against link loss.

The plugin draws each range's noise with a standard deviation that stays at
min_noise_stddev_cm up to noise_start_loss_db, then rises linearly to
max_noise_stddev_cm at noise_end_loss_db. Here:

- Each link's noise is the robust spread (1.4826 x MAD) of its ranges around
  its own median, so the antenna-delay offset and the persistent error of
  each position don't count as noise.
- Loss is the geometric one, L = 20 log10(d), which is what the plugin
  computes for a line-of-sight link with n = 2. The measured power isn't
  used: it saturates at short range (see 02_link_budget.py).
- Everything is reported per anchor first: anchor 2 is much noisier face to
  face, and the binned results are given with and without it.

Usage: python3 03_noise.py [path/to/data.zip]
"""

from __future__ import annotations

import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

import dataset

LOSS_BINS_DB = [-10, 6, 12, 18, 22, 26, 30, 40]


def robust_sd(x: np.ndarray) -> float:
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def links(exchanges):
    """One record per link with at least 5 exchanges."""
    grouped = defaultdict(list)
    for e in exchanges:
        grouped[(e.folder, e.file, e.anchor)].append(e)
    out = []
    for (folder, _, anchor), rows in grouped.items():
        if len(rows) < 5:
            continue
        err = np.array([e.error_m for e in rows])
        out.append({
            "folder": folder,
            "anchor": anchor,
            "loss_db": 20 * np.log10(rows[0].true_m),
            "sd_cm": 100 * robust_sd(err),
            "resid_cm": 100 * (err - np.median(err)),
        })
    return out


def report_bins(records, title):
    print(f"\n{title}")
    print(f"  {'loss (dB)':<11} {'dist. (m)':<11} {'links':>5} {'median sd':>9} {'p90 sd':>7} {'pooled sd':>9}")
    for lo, hi in zip(LOSS_BINS_DB, LOSS_BINS_DB[1:]):
        rs = [r for r in records if lo <= r["loss_db"] < hi]
        if not rs:
            continue
        sds = np.array([r["sd_cm"] for r in rs])
        pooled = robust_sd(np.concatenate([r["resid_cm"] for r in rs]))
        d_lo, d_hi = 10 ** (max(lo, -6) / 20), 10 ** (hi / 20)
        print(f"  {lo:>3}-{hi:<7} {d_lo:>4.1f}-{d_hi:<6.1f} {len(rs):>5} {np.median(sds):>9.1f} "
              f"{np.percentile(sds, 90):>7.1f} {pooled:>9.1f}")


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    records = links(dataset.load(zip_path))

    print("Per anchor: median of each link's robust sd (cm), and number of links")
    print(f"  {'anchor':<7} {'face to face':>14} {'lab':>12} {'corridor':>12}")
    for anchor in range(4):
        cells = []
        for folders in (("calibration_anc0", "calibration_anchors"), ("lab",), ("corridor",)):
            sds = [r["sd_cm"] for r in records if r["anchor"] == anchor and r["folder"] in folders]
            cells.append(f"{np.median(sds):5.1f} ({len(sds):>3})" if sds else f"{'-':>11}")
        print(f"  {anchor:<7} {cells[0]:>14} {cells[1]:>12} {cells[2]:>12}")

    report_bins(records, "All anchors, by geometric loss (sd in cm)")
    typical = [r for r in records if r["anchor"] != 2]
    report_bins(typical, "Without anchor 2, by geometric loss (sd in cm)")

    # Preset values, from the three typical anchors: anchor 2 is about 3x
    # noisier in every environment, with errors uncorrelated from one
    # exchange to the next (a noisier radio, not a drifting clock), so the
    # preset describes a typical unit. The noise barely grows: the floor is
    # the median below 22 dB, and it rises mildly to the median beyond 30 dB
    # (2 links only) where the link closes (noise_end = max_link_loss_db).
    floor = np.median([r["sd_cm"] for r in typical if r["loss_db"] < 22])
    top = np.median([r["sd_cm"] for r in typical if r["loss_db"] >= 30])
    print("\nPreset values (without anchor 2):")
    print(f"  min_noise_stddev_cm: {floor:.1f}  (median below 22 dB)")
    print(f"  max_noise_stddev_cm: {top:.1f}  (median beyond 30 dB, {sum(r['loss_db'] >= 30 for r in typical)} links)")
    print("  noise_start_loss_db: 22, noise_end_loss_db: = max_link_loss_db")


if __name__ == "__main__":
    main()
