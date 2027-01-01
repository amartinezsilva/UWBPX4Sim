#!/usr/bin/env python3
"""Step 5: Case II, ranging while moving.

Case II: two initiators (nodes 5, 6) on a UAV platform carried around the
arena at 1.0 m height, ranging with four static responders (nodes 1-4) on the
Husky (inside_responders) or at the corners (outside_responders), 16 runs.
Node mapping, checked against the ranges: node k on platform_0k (k = 1-4),
node 5 on uwb_01, node 6 on uwb_02.

Per run (see moving.py):
1. Time lag between ranges and OptiTrack: the one (-0.5 to +0.5 s, 10 ms
   steps) that minimises the residual's robust sd.
2. Residual: range - distance - k_P (L - L_P), with k_P = 1.0 cm/dB (Cases I
   and III) and L = 20 log10(d), minus each pair's median (its offset).
3. The residual by speed, and inside against outside: robust sd, sd within
   30 cm, and the share beyond 30 cm (outliers); and the short-term noise,
   from consecutive differences within each pair, in which error that
   changes slowly with position cancels.
4. Missed rounds: gaps in each pair's series longer than its usual period,
   against distance.

Runs inside the container (ROS 2 for the poses, numpy).

Usage: python3 05_case2_moving.py [dataset dir, default ~/datasets/tiers_uwb]
"""

from __future__ import annotations

import sys
from pathlib import Path

import bags
import moving

BODY = {1: "platform_01", 2: "platform_02", 3: "platform_03", 4: "platform_04", 5: "uwb_01", 6: "uwb_02"}


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else bags.DEFAULT_DIR
    summary = moving.Summary()
    print(f"{'run':<44} {'setup':<8} {'lag (ms)':>8} {'robust sd':>9} {'at lag 0':>9}")
    for db in sorted((root / "case_2").glob("*/ros2/*/*.db3")):
        setup = "inside" if "inside" in str(db) else "outside"
        ranges, poses = bags.read(db)
        lag, sd, sd0 = moving.best_lag(ranges, poses, BODY)
        print(f"{db.parent.name:<44} {setup:<8} {1000 * lag:>8.0f} {sd:>9.2f} {sd0:>9.2f}")
        summary.add(setup, moving.residuals(ranges, poses, BODY, lag))
    summary.print("responders")


if __name__ == "__main__":
    main()
