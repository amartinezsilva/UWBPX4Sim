#!/usr/bin/env python3
"""Step 2: Case I noise and bias against distance, boards facing each other.

Uses the three 0-degree settings per distance (one per rotation plane: the
same pose, recorded three times).

- Noise: the sd of each setting after removing gross outliers (more than
  30 cm from the setting's median), also with the 18.76 mm quantisation's
  share removed (Sheppard: var - q^2 / 12). The robust (MAD-based) sd can't
  be used: with this step it reads one step x 1.4826 almost everywhere.
- Bias: each setting's median error against L = 20 log10(d), fitted on the
  OptiTrack range (1-16 m) by least squares and by Theil-Sen (median of
  pairwise slopes, robust to the few anomalous settings), then compared with
  the nominal-only 18-50 m settings, whose ground truth is good to ~9 cm.

Usage: python3 02_case1_noise_bias.py [path/to/final_data.csv]
"""

from __future__ import annotations

import math
import statistics
import sys
from collections import defaultdict
from itertools import combinations
from pathlib import Path

import dataset

GROSS_M = 0.30


def theil_sen(x, y):
    slopes = [(y[j] - y[i]) / (x[j] - x[i]) for i, j in combinations(range(len(x)), 2) if x[j] != x[i]]
    k = statistics.median(slopes)
    return k, statistics.median([yi - k * xi for xi, yi in zip(x, y)])


def main() -> None:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_CSV
    facing = defaultdict(list)
    for r in dataset.load(path):
        if r.angle_deg == 0.0:
            facing[(r.nominal_m, r.plane)].append(r)

    q2 = (100 * dataset.QUANTUM_M) ** 2 / 12
    print("Noise facing each other, per distance (three settings pooled after removing each one's median)")
    print(f"  {'dist.':>5} {'n':>4} {'gross':>6} {'sd (cm)':>8} {'sd, quantisation removed':>25}")
    points = []   # (loss dB, median error cm, distance, has OptiTrack)
    noise_rows = []
    for d in sorted({k[0] for k in facing}):
        resid, n_all, gross = [], 0, 0
        for plane in ("yaw", "pitch", "roll"):
            v = facing.get((d, plane), [])
            if not v:
                continue
            errs = [100 * r.error_m for r in v]
            med = statistics.median(errs)
            kept = [e - med for e in errs if abs(e - med) <= 100 * GROSS_M]
            n_all += len(errs); gross += len(errs) - len(kept)
            resid += kept
            loss = 20 * math.log10(v[0].true_m)
            points.append((loss, med, d, v[0].opti_m is not None))
        sd = statistics.stdev(resid)
        sd_q = math.sqrt(max(sd ** 2 - q2, 0.0))
        noise_rows.append((d, sd_q))
        print(f"  {d:4.0f}m {n_all:>4} {100 * gross / n_all:>5.1f}% {sd:>8.2f} {sd_q:>25.2f}")

    opti = [(l, e) for l, e, _, o in points if o]
    x, y = [p[0] for p in opti], [p[1] for p in opti]
    k_ols, b_ols = statistics.linear_regression(x, y)
    k_ts, b_ts = theil_sen(x, y)
    r = statistics.correlation(x, y)
    print(f"\nBias against L = 20 log10(d), 1-16 m (OptiTrack), {len(opti)} settings (3 per distance):")
    print(f"  least squares: {k_ols:+.2f} cm/dB, {b_ols:+.1f} cm at 1 m (r = {r:.2f})")
    print(f"  Theil-Sen:     {k_ts:+.2f} cm/dB, {b_ts:+.1f} cm at 1 m")

    print("\nTheil-Sen fit against every distance: median of the three settings, and fit residual (cm)")
    for d in sorted({p[2] for p in points}):
        meds = [e for _, e, dd, _ in points if dd == d]
        loss = [l for l, _, dd, _ in points if dd == d][0]
        m = statistics.median(meds)
        truth = "OptiTrack" if [o for _, _, dd, o in points if dd == d][0] else "nominal"
        print(f"  {d:4.0f} m  L {loss:5.1f} dB  {truth:<9} median {m:+6.1f}  fit {k_ts * loss + b_ts:+6.1f}  "
              f"residual {m - (k_ts * loss + b_ts):+6.1f}")

    far = [(l, e) for l, e, _, o in points if not o]
    res_far = [e - (k_ts * l + b_ts) for l, e in far]
    print(f"\n18-50 m (nominal truth, +-9 cm): Theil-Sen residual median {statistics.median(res_far):+.1f} cm, "
          f"range {min(res_far):+.1f} to {max(res_far):+.1f} cm")


if __name__ == "__main__":
    main()
