#!/usr/bin/env python3
"""Step 6: Case IV, ranging between moving ground robots.

Case IV: Turtlebot4s, each with one DWM1001-DEV, ranging all-to-all while
some of them drive (the paper: two static, five moving), 3 runs. Node k
rides turtlebot<k>; turtlebot 8 has no OptiTrack pose, so its pairs are left
out. Same analysis as Case II (moving.py): time lag, residual by speed (the
faster of a pair's two robots), short-term noise, outliers, missed rounds.

Runs inside the container (ROS 2 for the poses, numpy).

Usage: python3 06_case4_moving.py [dataset dir, default ~/datasets/tiers_uwb]
"""

from __future__ import annotations

import sys
from pathlib import Path

import bags
import moving

BODY = {k: f"turtlebot{k}" for k in range(1, 9)}


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else bags.DEFAULT_DIR
    summary = moving.Summary()
    print(f"{'run':<8} {'robots':>6} {'pairs':>5} {'lag (ms)':>8} {'robust sd':>9} {'at lag 0':>9}")
    for db in sorted((root / "case_4").glob("ros2/*/*.db3")):
        ranges, poses = bags.read(db)
        lag, sd, sd0 = moving.best_lag(ranges, poses, BODY)
        res = moving.residuals(ranges, poses, BODY, lag)
        print(f"{db.parent.name:<8} {len(poses):>6} {len(res):>5} {1000 * lag:>8.0f} {sd:>9.2f} {sd0:>9.2f}")
        summary.add("Turtlebots", res)
    summary.print("(Case IV)")


if __name__ == "__main__":
    main()
