#!/usr/bin/env python3
"""Step 1: check the loader against the 2026-11 calibration of lps_twr.

Reproduces, before anything is replayed:
- the time lag between OptiTrack and the ranges: about 215 ms in every flight
  (the shift minimising the spread of the error, each anchor's median removed;
  negative: the true position is OptiTrack's that long before the range);
- per-anchor offsets on the fitting flights: -22.5 cm mean (the preset's
  November fit, at its reference loss), 7.3-18.0 cm robust sd per anchor;
- ranges per second per anchor: about 30.

Usage: python3 01_check.py [path/to/uwb_dataset.zip]
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import dataset


def robust_sd(x) -> float:
    x = np.asarray(x, float)
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def errors(flight, anchors, lag_shift_s=0.0):
    """{anchor: errors cm} over the flying part, with an extra lag shift."""
    out = {}
    for a, rows in flight.ranges.items():
        t = rows[:, 0] + lag_shift_s
        fly = flight.flying(t)
        d = np.linalg.norm(flight.tag_at(t[fly]) - np.array(anchors[a]), axis=1)
        out[a] = 100 * (rows[fly, 1] - d)
    return out


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    flights, anchors = dataset.load(zip_path, lag_s=0.0)   # lag estimated below

    print(f"{len(flights)} flights, {len(anchors)} anchors")
    print(f"{'flight':<36} {'set':<9} {'flying s':>8} {'ranges/s/anchor':>15} {'best lag ms':>11}")
    shifts = np.arange(-0.4, 0.401, 0.005)
    for f in flights:
        spread = []
        for s in shifts:
            e = errors(f, anchors, s)
            spread.append(robust_sd(np.concatenate([v - np.median(v) for v in e.values() if len(v)])))
        best = shifts[int(np.argmin(spread))]   # with the loader's lag set to 0
        t = np.sort(np.concatenate([r[:, 0] for r in f.ranges.values()]))
        t_fly = t[f.flying(t)]
        fly_s = t_fly[-1] - t_fly[0]
        rate = np.mean([f.flying(r[:, 0]).sum() for r in f.ranges.values()]) / fly_s
        print(f"{f.name:<36} {'held out' if f.held_out else 'fit':<9} {fly_s:>8.1f} {rate:>15.1f} {1000 * best:>11.0f}")

    flights, anchors = dataset.load(zip_path)              # the calibration's 215 ms
    fit = [f for f in flights if not f.held_out]
    print(f"\nPer-anchor error on the {len(fit)} fitting flights (lag {1000 * dataset.LAG_S:.0f} ms):")
    pooled = {a: np.concatenate([errors(f, anchors)[a] for f in fit]) for a in dataset.ANCHORS}
    for a, e in pooled.items():
        print(f"  anchor {a}: {len(e):5d} ranges, median {np.median(e):+6.1f} cm, robust sd {robust_sd(e):5.1f} cm")
    meds = [np.median(e) for e in pooled.values()]
    print(f"  mean of the medians {np.mean(meds):+.1f} cm, sd {np.std(meds, ddof=1):.1f} cm "
          f"[November: offsets -22.5 cm mean, 6.9 cm sd, at the reference loss; robust sd 7.4-18.0 cm]")


if __name__ == "__main__":
    main()
