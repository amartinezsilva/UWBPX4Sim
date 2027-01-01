#!/usr/bin/env python3
"""Step 9: real against simulated (08_replay.py's output), the standard comparison.

Loads Cases I and III as links and passes them to the shared comparison
(tools/calibration/plugin_replay/compare.py: evaluate), which every preset
uses: noise shape, received-power bias within anchor, coverage, and the same
numbers.

- Case I (environment "case1"): one link per distance (1-50 m) and 0-degree
  setting (three per distance, one per rotation plane; anchor 0). Attempts
  aren't logged, so its coverage reads "not measured". The same ranges fill
  the face-to-face section.
- Case III ("case3"): one link per pair and layout (anchor: the higher-numbered
  radio), attempts counted from gaps in each pair's series (as in steps 5-6).

The preset centres offsets on zero, so each case's uncalibrated mean is
removed from its real errors: +17.3 cm for Case I's pair (step 2's fit at
2 m) and +29.0 cm per pair for Case III (step 4). The simulated ranges are
rounded to the data's resolution (Case I 18.76 mm, Case III 1 cm) before
comparing, so the distributions are compared at the same resolution; the
comparison uses it for the noise histogram's bins and to dither the robust statistics. Case I's three recordings of the
0-degree pose (one per rotation plane) give the real-against-real reference.

Saves docs/images/dwm1001dev_static.png. Runs inside the container (ROS 2,
numpy, scipy, matplotlib).

Usage: python3 09_compare.py [dataset dir, default ~/datasets/tiers_uwb]
"""

from __future__ import annotations

import math
import statistics
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

import bags
import dataset

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import compare  # noqa: E402

SIM = HERE / "build" / "replay" / "sim.txt"
FIGURE = HERE.parents[2] / "docs" / "images" / "dwm1001dev_static.png"
MEAN_OFFSET_CM = {"case1": 17.3, "case3": 29.0}
# The data's range resolution: Case I's firmware float32 step, Case III's 1 cm rounding.
RESOLUTION_CM = {"case1": 100 * dataset.QUANTUM_M, "case3": 1.0}
ENVS = ("case1", "case3")
CASE1_RATE_HZ = 45.0   # the paper's Case I rate: the CSV has no timestamps


class Geometry:
    """True distances of the simulated links (compare.load_sim's interface)."""

    def __init__(self, positions):
        self.positions = positions   # {layout: {robot: (x, y, z)}}

    def true_m(self, env, point, anchor):
        if env == "case1":
            return float(point)
        layout, tag = point.rsplit("-", 1)
        return math.dist(self.positions[layout][int(tag)], self.positions[layout][anchor])


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else bags.DEFAULT_DIR
    real, real_face = {}, defaultdict(list)

    settings = defaultdict(list)
    for r in dataset.load(root / "final_data.csv"):
        if r.angle_deg == 0.0:
            settings[(r.nominal_m, r.plane)].append(r)
    for (d, plane), rs in sorted(settings.items()):
        err = np.array([100 * r.error_m - MEAN_OFFSET_CM["case1"] for r in rs])
        # Case I has no timestamps: row order at the paper's 45 Hz (approximate).
        real[("case1", f"{d:g}-{plane}", 0)] = {"d": statistics.median(r.true_m for r in rs),
                                                "err": err, "k": len(err), "n": 0,
                                                "t_s": np.arange(len(err)) / CASE1_RATE_HZ}
        real_face[d] += list(err)

    positions = {}
    for db in sorted((root / "case_3").glob("*/*.db3")):
        ranges, poses = bags.read(db)
        layout = db.parent.name.split("_")[0]
        pos = {int(b.removeprefix("turtlebot")): tuple(statistics.median(p[c] for p in ps) for c in (1, 2, 3))
               for b, ps in poses.items()}
        positions[layout] = pos
        for (i, j), rs in ranges.items():
            d = math.dist(pos[i], pos[j])
            dt = np.diff([t for t, _ in rs])
            missed = int(np.maximum(np.round(dt / np.median(dt)) - 1, 0).sum())
            real[("case3", f"{layout}-{i}", j)] = {
                "d": d, "err": np.array([100 * (r - d) - MEAN_OFFSET_CM["case3"] for _, r in rs]),
                "k": len(rs), "n": len(rs) + missed, "t_s": np.array([t for t, _ in rs])}

    sim, sim_face = compare.load_sim(SIM, Geometry(positions))
    for (env, point, _, rep), link in sim.items():
        # Round the simulated ranges to the data's output resolution, so both
        # sides are compared at the same resolution (comparison only; the
        # plugin's ranges aren't quantised).
        q = RESOLUTION_CM[env]
        ranges_cm = 100 * link["d"] + link["err"]
        link["err"] = q * np.round(ranges_cm / q) - 100 * link["d"]
        # load_sim reads Case I's labels as environment "case1", position "<d>";
        # its face-to-face section expects them keyed by (distance, replicate).
        if env == "case1":
            sim_face[(float(point), rep)] = list(link["err"])
    # Real-against-real reference: Case I's 0-degree pose was recorded three
    # times, once per rotation plane; yaw against pitch and roll.
    case1 = {k: v for k, v in real.items() if k[0] == "case1"}
    reference = {"case1": ([v for k, v in case1.items() if k[1].endswith("-yaw")],
                           [v for k, v in case1.items() if not k[1].endswith("-yaw")])}
    compare.evaluate(real, dict(real_face), sim, sim_face, FIGURE, envs=ENVS,
                     resolution_cm=RESOLUTION_CM, reference=reference)


if __name__ == "__main__":
    main()
