#!/usr/bin/env python3
"""Step 7: Case I, the effect of antenna orientation. Analysis only.

One node is rotated about one axis (yaw, pitch or roll) by 90, 180 or 270
degrees, at every distance; 0 degrees (boards facing each other) is
recorded once per plane. Each rotated setting is compared with the 0-degree
setting of the same plane at the same distance, so the distance effect
(received-power bias) and the antenna delay cancel:

- shift: median error of the rotated setting minus that of the 0-degree one;
- noise: sd within 30 cm of the median (as in step 2), against the
  0-degree setting's;
- gross: share of ranges more than 30 cm from the setting's median.

The three 0-degree settings at a distance (one per plane) show how much a
shift can come from setting the pair up again: their spread is the
repositioning noise every shift carries.

Usage: python3 07_case1_orientation.py [path/to/final_data.csv]
"""

from __future__ import annotations

import statistics
import sys
from collections import defaultdict
from pathlib import Path

import dataset

GROSS_CM = 30.0
PLANES = ("yaw", "pitch", "roll")
ANGLES = (90.0, 180.0, 270.0)


def stats(rs):
    errs = [100 * r.error_m for r in rs]
    med = statistics.median(errs)
    kept = [e for e in errs if abs(e - med) <= GROSS_CM]
    return med, statistics.stdev(kept), 1 - len(kept) / len(errs)


def summarise(values):
    q = statistics.quantiles(values, n=4)
    return f"{statistics.median(values):+6.1f} [{q[0]:+6.1f}, {q[2]:+6.1f}]"


def main() -> None:
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_CSV
    settings = defaultdict(list)
    for r in dataset.load(path):
        settings[(r.nominal_m, r.plane, r.angle_deg)].append(r)
    st = {k: stats(v) for k, v in settings.items()}
    distances = sorted({k[0] for k in settings})

    print("Repositioning noise: spread of the three 0-degree medians at each distance")
    spread = [statistics.stdev([st[(d, p, 0.0)][0] for p in PLANES]) for d in distances]
    print(f"  sd across planes, median over distances: {statistics.median(spread):.1f} cm "
          f"(so a shift carries ~{statistics.median(spread) * 2 ** 0.5:.1f} cm of it)")

    for label, keep in (("1-16 m (OptiTrack)", lambda d: d <= 16), ("18-50 m (nominal)", lambda d: d > 16)):
        ds = [d for d in distances if keep(d)]
        print(f"\n{label}: shift vs 0 deg, median [quartiles] over {len(ds)} distances (cm); "
              f"noise ratio vs 0 deg; gross share")
        print(f"  {'plane':<6} {'angle':>5} {'shift (cm)':>26} {'noise ratio':>12} {'gross':>7}")
        for plane in PLANES:
            for angle in ANGLES:
                shift = [st[(d, plane, angle)][0] - st[(d, plane, 0.0)][0] for d in ds]
                ratio = [st[(d, plane, angle)][1] / st[(d, plane, 0.0)][1] for d in ds]
                gross = statistics.mean(st[(d, plane, angle)][2] for d in ds)
                print(f"  {plane:<6} {angle:>5.0f} {summarise(shift):>26} {statistics.median(ratio):>12.2f} "
                      f"{100 * gross:>6.1f}%")

    print("\nShift against distance, 1-50 m (cm): does the effect grow with distance?")
    print(f"  {'dist.':>5} " + " ".join(f"{p[:1]}{int(a):>3}" .rjust(7) for p in PLANES for a in ANGLES))
    for d in distances:
        row = [st[(d, p, a)][0] - st[(d, p, 0.0)][0] for p in PLANES for a in ANGLES]
        print(f"  {d:>4.0f}m " + " ".join(f"{x:+7.1f}" for x in row))


if __name__ == "__main__":
    main()
