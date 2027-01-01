#!/usr/bin/env python3
"""Step 1: check the loader against the earlier calibration of lps_tdoa.

Reproduces, before anything is replayed (docs/validation.md, lps_tdoa):
- static LOS noise about 5-6 cm, and the distance test's means drifting from
  about +8 cm at 1 m to -6 cm at 6.5 m;
- each obstacle's shift of the mean against the LOS reference (los-data):
  cardboard +0.5, foam -0.4, plastic -3.5, wooden cabinet -9.4, wooden
  shelf -16.8, metal -35.2 cm;
- flights: about 0.7 % corrupted samples (errors of up to 120 m), excluded;
and measures what the earlier notes don't give: the static tests' row rate,
the flights' rates per pair, and the time lag between Vicon and the TDOA
(the shift minimising the error spread, each pair's median removed).

Usage: python3 01_check.py [path/to/util/dataset]
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import dataset

GROSS_M = 1.0


def robust_sd(x) -> float:
    x = np.asarray(x, float)
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def static_checks(root: Path) -> None:
    tests = dataset.load_static(root)
    print("Static tests (tdoa12, cm)")
    print(f"  {'test':16s} {'d1 m':>5s} {'n':>5s} {'rate Hz':>7s} {'mean':>7s} {'robust sd':>9s}")
    for s in tests:
        if s.group not in ("dist", "los"):
            continue
        e = s.errors_cm
        d1 = np.linalg.norm(s.tag - s.anchors[1])
        print(f"  {s.name:16s} {d1:5.2f} {len(e):5d} {len(e) / dataset.STATIC_DURATION_S:7.1f} {e.mean():+7.2f} {robust_sd(e):9.2f}")
    angle = [s for s in tests if s.group == "angle"]
    print(f"  angle tests: robust sd {min(robust_sd(s.errors_cm) for s in angle):.2f}-"
          f"{max(robust_sd(s.errors_cm) for s in angle):.2f} cm")

    los = next(s for s in tests if s.name == "los-data").errors_cm.mean()
    print("Obstacle shift, pooled mean minus LOS mean (cm)")
    for kind in dataset.OBSTACLE_KINDS:
        e = np.concatenate([s.errors_cm for s in tests if s.obstacle == kind])
        print(f"  {kind:16s} {e.mean() - los:+7.1f}   (n {len(e)})")


def flight_errors(f, shift_s=0.0):
    """{pair: (t, error m)} with the TDOA time shifted by shift_s."""
    out = {}
    for pair, rows in f.tdoa.items():
        t = rows[:, 0] + shift_s
        inside = (t >= f.track[0, 0]) & (t <= f.track[-1, 0])
        out[pair] = (rows[inside, 0], rows[inside, 1] - f.truth_m(pair, t[inside]))
    return out


def flight_checks(root: Path) -> None:
    print("Flights (TDOA2)")
    print(f"  {'flight':26s} {'pairs':>5s} {'Hz/pair':>7s} {'gross %':>7s} {'max |e| m':>9s} {'lag ms':>6s} {'robust sd cm':>12s}")
    shifts = np.arange(-0.10, 0.101, 0.005)
    total, gross = 0, 0
    for name in dataset.flight_names(root):
        f = dataset.load_flight(name, root)
        errs = flight_errors(f)
        e_all = np.concatenate([e for _, e in errs.values()])
        bad = np.abs(e_all - np.median(e_all)) >= GROSS_M
        total += len(e_all); gross += bad.sum()
        duration = f.track[-1, 0] - f.track[0, 0]
        rate = np.mean([len(t) for t, _ in errs.values()]) / duration

        def spread(shift):
            parts = []
            for t, e in flight_errors(f, shift).values():
                keep = np.abs(e - np.median(e)) < GROSS_M
                parts.append(e[keep] - np.median(e[keep]))
            return robust_sd(np.concatenate(parts))
        s = [spread(x) for x in shifts]
        best = shifts[int(np.argmin(s))]
        print(f"  {name:26s} {len(f.tdoa):5d} {rate:7.1f} {100 * bad.mean():7.2f} {np.abs(e_all).max():9.1f} "
              f"{1000 * best:+6.0f} {100 * min(s):12.2f}")
    print(f"  gross (>= {GROSS_M:.0f} m from the flight's median): {100 * gross / total:.2f} % of {total}")


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ROOT
    static_checks(root)
    flight_checks(root)


if __name__ == "__main__":
    main()
