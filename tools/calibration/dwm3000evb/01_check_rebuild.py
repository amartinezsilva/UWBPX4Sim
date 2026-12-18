#!/usr/bin/env python3
"""Step 1: check the rebuilt DW3000 ranges against the published calibration.

The rebuild (dataset.py) was recovered from the 2026-11-18 calibration; this
reproduces the numbers that calibration published, in
docs/measurement_model.md and the preset's comments:

- 3.8 % of the exchanges excluded as corrupted;
- anchor offsets at 2 m: -1.2 cm mean, 3.1 cm sd;
- noise within a link: 2-3 cm in the surveys, 3-5 cm face to face.

Usage: python3 01_check_rebuild.py [path/to/data.zip]
"""

from __future__ import annotations

import statistics
import sys
from collections import defaultdict
from pathlib import Path

import dataset


def robust_sd(x) -> float:
    m = statistics.median(x)
    return 1.4826 * statistics.median([abs(v - m) for v in x])


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    ex = dataset.load(zip_path)
    print(f"Malformed log lines skipped: {dataset.SKIPPED['lines']}\n")

    print("Exchanges and corrupted share per folder:")
    for folder in dataset.FOLDERS:
        rows = [e for e in ex if e.folder == folder]
        bad = sum(e.corrupt for e in rows)
        print(f"  {folder:<20} {len(rows):>5} exchanges, {bad:>4} corrupted ({100 * bad / len(rows):.1f} %)")
    bad = sum(e.corrupt for e in ex)
    print(f"  {'all':<20} {len(ex):>5} exchanges, {bad:>4} corrupted ({100 * bad / len(ex):.1f} %)  [published: 3.8 %]")

    good = [e for e in ex if not e.corrupt]
    offsets = {}
    for a in range(4):
        errs = [100 * e.error_m for e in good if e.folder.startswith("calibration") and e.anchor == a and e.true_m == 2.0]
        offsets[a] = statistics.median(errs)
    vals = list(offsets.values())
    print("\nAnchor offsets at 2 m (cm): " + ", ".join(f"{a}: {v:+.1f}" for a, v in offsets.items()))
    print(f"  mean {statistics.mean(vals):+.1f}, sd {statistics.stdev(vals):.1f}  [published: -1.2, 3.1]")

    links = defaultdict(list)
    for e in good:
        links[(e.folder, e.file, e.anchor)].append(100 * e.error_m)
    print("\nNoise within a link (median of the links' robust sd, links with >= 5 ranges):")
    for name, folders in (("face to face", ("calibration_anc0", "calibration_anchors")), ("surveys", ("lab", "corridor"))):
        sds = [robust_sd(v) for (f, _, _), v in links.items() if f in folders and len(v) >= 5]
        q = statistics.quantiles(sds, n=10)
        print(f"  {name:<13} {len(sds):>3} links: median {statistics.median(sds):.1f} cm, "
              f"10-90 % {q[0]:.1f}-{q[-1]:.1f} cm")
    print("  [published: 3-5 cm face to face, 2-3 cm in the surveys]")


if __name__ == "__main__":
    main()
