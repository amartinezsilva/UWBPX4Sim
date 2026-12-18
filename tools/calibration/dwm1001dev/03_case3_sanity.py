#!/usr/bin/env python3
"""Step 3: Case III sanity check. No fitting.

Case III: eight Turtlebot4s standing still, one DWM1001-DEV each, ranging
all-to-all, in three layouts (army, corner, diagonal). Per layout: the
robots' OptiTrack positions and how much they moved, and per pair the true
distance (between the robots' OptiTrack origins, which aren't the antennas:
the node's mounting isn't documented), the number of ranges, the median
error and the noise.

Runs inside the container (ROS 2 for the poses).

Usage: python3 03_case3_sanity.py [dataset dir, default ~/datasets/tiers_uwb]
"""

from __future__ import annotations

import math
import statistics
import sys
from pathlib import Path

import bags


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else bags.DEFAULT_DIR
    for db in sorted((root / "case_3").glob("*/*.db3")):
        ranges, poses = bags.read(db)
        poses = {int(b.removeprefix("turtlebot")): ps for b, ps in poses.items()}
        print(f"=== {db.parent.name}: {len(poses)} robots, {len(ranges)} pairs")
        pos = {}
        for k, ps in sorted(poses.items()):
            pos[k] = tuple(statistics.median(p[i] for p in ps) for i in (1, 2, 3))
            moved = max(math.dist(p[1:], pos[k]) for p in ps)
            print(f"  robot {k}: ({pos[k][0]:5.2f}, {pos[k][1]:5.2f}, {pos[k][2]:4.2f}) m, "
                  f"moved at most {100 * moved:.1f} cm")
        print(f"  {'pair':<6} {'dist. (m)':>9} {'ranges':>7} {'rate (Hz)':>9} {'median err (cm)':>16} {'sd (cm)':>8}")
        for (i, j), rs in sorted(ranges.items()):
            d = math.dist(pos[i], pos[j])
            errs = [100 * (r - d) for _, r in rs]
            rate = (len(rs) - 1) / (rs[-1][0] - rs[0][0])
            print(f"  {i}-{j:<4} {d:>9.2f} {len(rs):>7} {rate:>9.1f} {statistics.median(errs):>+16.1f} "
                  f"{statistics.stdev(errs):>8.1f}")


if __name__ == "__main__":
    main()
