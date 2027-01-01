#!/usr/bin/env python3
"""Step 1: load the DW1000 ranges and check them against ground truth.

No fitting: per folder, how many exchanges and links there are, the
distances covered and the median range error, plus each anchor's median
error face to face, where the offset is easiest to read.

Usage: python3 01_sanity.py [path/to/data.zip]
"""

from __future__ import annotations

import statistics
import sys
from collections import defaultdict
from pathlib import Path

import dataset


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    exchanges = dataset.load(zip_path)

    by_folder = defaultdict(list)
    for e in exchanges:
        by_folder[e.folder].append(e)

    # Gross errors are counted from each link's own median, not from the
    # true distance, so the ~80 cm antenna-delay offset doesn't count.
    link_errs = defaultdict(list)
    for e in exchanges:
        link_errs[(e.file, e.anchor)].append(e.error_m)
    link_median = {k: statistics.median(v) for k, v in link_errs.items()}

    print(f"{'folder':<20} {'files':>5} {'exch.':>6} {'links':>5} {'dist. (m)':>11} "
          f"{'median err (cm)':>15} {'>1 m off link median':>20}")
    for folder in dataset.FOLDERS:
        rows = by_folder.get(folder, [])
        if not rows:
            print(f"{folder:<20} no exchanges")
            continue
        files = {e.file for e in rows}
        links = {(e.file, e.anchor) for e in rows}
        dists = [e.true_m for e in rows]
        errs = [e.error_m for e in rows]
        gross = sum(abs(e.error_m - link_median[(e.file, e.anchor)]) > 1.0 for e in rows)
        print(f"{folder:<20} {len(files):>5} {len(rows):>6} {len(links):>5} "
              f"{min(dists):>5.1f}-{max(dists):<5.1f} {100 * statistics.median(errs):>15.1f} "
              f"{gross:>20}")

    print("\nFace to face, median error per anchor and distance (cm):")
    calib = defaultdict(list)
    for e in exchanges:
        if e.folder.startswith("calibration"):
            calib[(e.anchor, e.true_m)].append(e.error_m)
    for (anchor, dist), errs in sorted(calib.items()):
        print(f"  anchor {anchor}  {dist:>3.1f} m  n={len(errs):>3}  "
              f"median {100 * statistics.median(errs):>6.1f}  sd {100 * statistics.pstdev(errs):>5.1f}")


if __name__ == "__main__":
    main()
