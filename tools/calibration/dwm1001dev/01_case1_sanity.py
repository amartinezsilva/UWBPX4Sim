#!/usr/bin/env python3
"""Step 1: Case I sanity check. No fitting.

- What's there: settings per distance and plane, ranges per setting.
- Ground truth: OptiTrack against the nominal distance where both exist
  (1-16 m), to judge how far the nominal-only 18-50 m data can be trusted.
- The boards facing each other (0 degrees, recorded once per plane, so
  three times per distance): median error and noise against distance.

Usage: python3 01_case1_sanity.py [path/to/final_data.csv]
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
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_CSV
    ranges = dataset.load(path)

    settings = defaultdict(list)
    for r in ranges:
        settings[(r.nominal_m, r.plane, r.angle_deg)].append(r)
    distances = sorted({r.nominal_m for r in ranges})
    sizes = [len(v) for v in settings.values()]
    print(f"{len(ranges)} ranges, {len(settings)} settings: {len(distances)} distances "
          f"({distances[0]:g}-{distances[-1]:g} m) x 3 planes x 4 angles; "
          f"{min(sizes)}-{max(sizes)} ranges per setting")
    with_opti = sorted({r.nominal_m for r in ranges if r.opti_m is not None})
    print(f"OptiTrack ground truth at {with_opti[0]:g}-{with_opti[-1]:g} m; nominal only beyond")

    print("\nOptiTrack minus nominal distance, per distance (cm): median, min, max over settings")
    for d in with_opti:
        diffs = [statistics.median([100 * (r.opti_m - r.nominal_m) for r in v])
                 for (dd, _, _), v in settings.items() if dd == d]
        print(f"  {d:4.0f} m  {statistics.median(diffs):+6.1f}  {min(diffs):+6.1f}  {max(diffs):+6.1f}")

    print("\nFacing each other (0 deg), per distance: the three planes' 0-deg settings")
    print(f"  {'dist.':>5} {'truth':<9} {'median error (cm), yaw/pitch/roll':>36} {'noise robust sd (cm)':>22}")
    for d in distances:
        meds, sds, truth = [], [], ""
        for plane in ("yaw", "pitch", "roll"):
            v = settings.get((d, plane, 0.0), [])
            if not v:
                meds.append(float("nan")); sds.append(float("nan")); continue
            errs = [100 * r.error_m for r in v]
            meds.append(statistics.median(errs))
            sds.append(robust_sd(errs))
            truth = "OptiTrack" if v[0].opti_m is not None else "nominal"
        print(f"  {d:4.0f}m {truth:<9} {'  '.join(f'{m:+7.1f}' for m in meds):>36} "
              f"{'  '.join(f'{s:4.1f}' for s in sds):>22}")


if __name__ == "__main__":
    main()
