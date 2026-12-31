#!/usr/bin/env python3
"""Step 3: real against simulated (02_replay.py's output), the standard comparison.

Loads the 12 flights as links, one per anchor and flight, splits them into
0.5 m segments of true distance (compare.segment_by_distance: the link
definition for moving experiments), and passes them to the shared comparison
(tools/calibration/plugin_replay/compare.py: evaluate).
Two experiments (environments): the 6 held-out flights ("heldout", the
result to cite) and the 6 used to fit the preset ("fit").

- Real errors: the flying part only, the lag applied (dataset.py), with the
  anchors' uncalibrated mean (-22.5 cm, the November fit) removed, since the
  preset centres offsets on zero.
- Attempts aren't logged (the log repeats the last range), so packet
  reception reads "not measured" for the real data.
- Real-against-real reference: the two real flights of each trajectory, the
  fitting flights against the held-out ones.
- The spatial correlation uses each anchor's whole flight (a time series); the
  other metrics use the 0.5 m segments.
- Motion: each range's speed from the recorded path (real and simulated
  alike), for the tail share and noise per speed band.

Saves docs/images/lps_twr_flights.png. Runs inside the container (numpy,
scipy, matplotlib).

Usage: python3 03_compare.py [path/to/uwb_dataset.zip]
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import dataset

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import compare  # noqa: E402

SIM = HERE / "build" / "replay" / "sim.txt"
FIGURE = HERE.parents[2] / "docs" / "images" / "lps_twr_flights.png"
MEAN_OFFSET_CM = -22.5
SEGMENT_M = 0.5
ENVS = ("heldout", "fit")


def speed(flight, t, half_window_s=0.05):
    """The tag's speed (m/s) at times t, from its recorded path."""
    return np.linalg.norm(flight.tag_at(t + half_window_s) - flight.tag_at(t - half_window_s), axis=-1) / (2 * half_window_s)


def flying_start(flight):
    """When the flying part starts, on the ranges' clock (as in 02_replay.py)."""
    t = np.sort(np.concatenate([r[:, 0] for r in flight.ranges.values()]))
    return t[flight.flying(t)][0]


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    flights, anchors = dataset.load(zip_path)
    real = {}
    for f in flights:
        env = "heldout" if f.held_out else "fit"
        for a, rows in f.ranges.items():
            t = rows[:, 0]
            fly = f.flying(t)
            d = np.linalg.norm(f.tag_at(t[fly]) - np.array(anchors[a]), axis=1)
            real[(env, f.name, a)] = {"d": float(np.median(d)), "truth_m": d, "t_s": t[fly],
                                      "speed": speed(f, t[fly]),
                                      "err": 100 * (rows[fly, 1] - d) - MEAN_OFFSET_CM,
                                      "k": int(fly.sum()), "n": 0}
    sim, _ = compare.load_sim(SIM)
    # Simulated ranges' times start at the flight's flying start (02_replay.py):
    # their speed is the same recorded path's.
    by_name = {f.name: f for f in flights}
    for (env, name, a, rep), link in sim.items():
        f = by_name[name]
        link["speed"] = speed(f, link["t_s"] + flying_start(f))
    flights_real, flights_sim = real, sim         # whole time series, for the spatial correlation
    real, sim = compare.segment_by_distance(real, SEGMENT_M), compare.segment_by_distance(sim, SEGMENT_M)
    pairs = ([v for k, v in real.items() if k[0] == "fit"], [v for k, v in real.items() if k[0] == "heldout"])
    compare.evaluate(real, {}, sim, {}, FIGURE, envs=ENVS,
                     reference={"heldout": pairs, "fit": pairs, "all": pairs},
                     time_links=(flights_real, flights_sim))


if __name__ == "__main__":
    main()
