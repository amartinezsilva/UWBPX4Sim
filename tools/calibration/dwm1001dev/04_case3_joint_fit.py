#!/usr/bin/env python3
"""Step 4: Case III joint fit of the received-power bias and each radio's offset.

Every pair's median error, in all three layouts (84 points), is modelled as

    e_ij = k_P (L_ij - L_P) + o_i + o_j,   L = 20 log10(d),  L_P = 6 dB (2 m),

with one slope and an offset per radio (nine unknowns). Fitted by least
squares and by a Huber loss (iteratively reweighted, threshold 1.345 x the
residuals' robust sd), which down-weights the few anomalous pairs. Then:

- the offsets' mean (the common, uncalibrated antenna delay) and spread; a
  pair's offset is the sum of two radios', so its spread is sqrt(2) times
  theirs: that's what the preset's pair offsets reproduce;
- the residual: what slope and offsets don't explain (mounting geometry,
  multipath at particular spots);
- stability: the fit refitted with each layout left out.

Runs inside the container (ROS 2 for the poses, numpy).

Usage: python3 04_case3_joint_fit.py [dataset dir, default ~/datasets/tiers_uwb]
"""

from __future__ import annotations

import math
import statistics
import sys
from pathlib import Path

import numpy as np

import bags

L_P = 6.0
NODES = range(1, 9)


def pair_medians(root: Path):
    """[(layout, i, j, loss dB, median error cm)] over Case III."""
    out = []
    for db in sorted((root / "case_3").glob("*/*.db3")):
        ranges, poses = bags.read(db)
        poses = {int(b.removeprefix("turtlebot")): ps for b, ps in poses.items()}
        pos = {k: [statistics.median(p[c] for p in ps) for c in (1, 2, 3)] for k, ps in poses.items()}
        for (i, j), rs in sorted(ranges.items()):
            d = math.dist(pos[i], pos[j])
            out.append((db.parent.name.split("_")[0], i, j, 20 * math.log10(d),
                        statistics.median(100 * (r - d) for _, r in rs)))
    return out


def design(points):
    X = np.zeros((len(points), 1 + len(NODES)))
    for row, (_, i, j, loss, _) in enumerate(points):
        X[row, 0] = loss - L_P
        X[row, i] = X[row, j] = 1.0
    return X, np.array([p[4] for p in points])


def fit(points, huber=False):
    X, y = design(points)
    w = np.ones(len(y))
    for _ in range(50 if huber else 1):
        sw = np.sqrt(w)
        beta = np.linalg.lstsq(X * sw[:, None], y * sw, rcond=None)[0]
        r = y - X @ beta
        if not huber:
            break
        s = 1.4826 * np.median(np.abs(r - np.median(r)))
        c = 1.345 * s
        w = np.where(np.abs(r) <= c, 1.0, c / np.abs(r))
    return beta, y - X @ beta, w


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else bags.DEFAULT_DIR
    points = pair_medians(root)
    print(f"{len(points)} pair medians, {len({p[0] for p in points})} layouts, "
          f"L {min(p[3] for p in points):.1f}-{max(p[3] for p in points):.1f} dB")

    results = {}
    for name, huber in (("least squares", False), ("Huber", True)):
        beta, resid, w = fit(points, huber)
        results[name] = beta
        off = beta[1:]
        print(f"\n{name}: k_P {beta[0]:+.2f} cm/dB; residual sd {resid.std(ddof=9):.1f} cm, "
              f"robust {1.4826 * np.median(np.abs(resid - np.median(resid))):.1f} cm")
        print("  radio offsets at L_P (cm): " + "  ".join(f"{k}: {o:+.1f}" for k, o in zip(NODES, off)))
        print(f"  mean {off.mean():+.1f} cm (common antenna delay), sd {off.std(ddof=1):.1f} cm across radios; "
              f"pair offsets (sum of two radios, mean removed): sd {math.sqrt(2) * off.std(ddof=1):.1f} cm")
        if huber:
            worst = np.argsort(w)[:5]
            print("  most down-weighted: " + ", ".join(
                f"{points[r][0]} {points[r][1]}-{points[r][2]} (residual {resid[r]:+.1f}, weight {w[r]:.2f})"
                for r in worst))

    print("\nStability, Huber fit with one layout left out:")
    for layout in sorted({p[0] for p in points}):
        beta, _, _ = fit([p for p in points if p[0] != layout], huber=True)
        off = beta[1:]
        print(f"  without {layout:<8} k_P {beta[0]:+.2f} cm/dB, offsets mean {off.mean():+.1f}, "
              f"sd {off.std(ddof=1):.1f} cm; largest change of a radio's offset vs all layouts "
              f"{np.max(np.abs(off - results['Huber'][1:])):.1f} cm")


if __name__ == "__main__":
    main()
