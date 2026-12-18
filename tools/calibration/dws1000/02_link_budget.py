#!/usr/bin/env python3
"""Step 2: link budget -- path-loss exponent and maximum link loss.

The plugin's link loss is L = 10 n log10(d) (+ obstacles), relative to 1 m,
and a link closes at max_link_loss_db. Here:

- n is fitted per environment as received power against log10(distance),
  one point per link (its median), so links with more exchanges don't weigh
  more. Same split as the DWM3000EVB preset: face to face, lab, the first
  20 m of the corridor and the whole corridor.
- The 1 m level is the face-to-face fit at 1 m, fitted from 1.5 m on (closer,
  rx_pwr saturates); max_link_loss_db is how far below it the weakest
  received exchange is.

Both power estimates are fitted: rx_pwr (total received power) and fp_pwr
(first path). The DW1000's estimates are only linear up to about -85 dBm
(it under-reports stronger signals; DW1000 User Manual, sec. 4.7), so close
links read low and flatten the slope.

Usage: python3 02_link_budget.py [path/to/data.zip]
"""

from __future__ import annotations

import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

import dataset


def link_medians(exchanges, power_attr):
    """[(distance m, median power dBm)] per link."""
    links = defaultdict(list)
    for e in exchanges:
        links[(e.file, e.anchor)].append((e.true_m, getattr(e, power_attr)))
    return [(v[0][0], float(np.median([p for _, p in v]))) for v in links.values()]


def fit(points):
    """Power = P1 - 10 n log10(d): returns (n, P1 at 1 m, rms residual dB)."""
    d = np.array([p[0] for p in points])
    pw = np.array([p[1] for p in points])
    slope, p1 = np.polyfit(np.log10(d), pw, 1)
    resid = pw - (p1 + slope * np.log10(d))
    return -slope / 10.0, p1, float(np.sqrt(np.mean(resid ** 2)))


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    ex = dataset.load(zip_path)

    # Face to face, rx_pwr is flat (saturated) at about -70 dBm from 0.5 to
    # 1.5 m, then falls like free space. The fit starts at 1.5 m, and its
    # value at 1 m (extrapolated) is the 1 m level.
    groups = {
        "face to face, >= 1.5 m": [e for e in ex if e.folder == "calibration_anc0" and e.true_m >= 1.5],
        "face to face, all": [e for e in ex if e.folder == "calibration_anc0"],
        "lab": [e for e in ex if e.folder == "lab"],
        "corridor, up to 20 m": [e for e in ex if e.folder == "corridor" and e.true_m <= 20],
        "corridor, all": [e for e in ex if e.folder == "corridor"],
    }

    p1_ref = {}
    for attr in ("rx_pwr", "fp_pwr"):
        print(f"\n{attr}: path-loss exponent per environment (one point per link)")
        print(f"  {'environment':<26} {'links':>5} {'n':>5} {'P(1 m) dBm':>10} {'rms dB':>7}")
        for name, rows in groups.items():
            pts = link_medians(rows, attr)
            n, p1, rms = fit(pts)
            print(f"  {name:<26} {len(pts):>5} {n:>5.2f} {p1:>10.1f} {rms:>7.1f}")
            if name == "face to face, >= 1.5 m":
                p1_ref[attr] = p1

    print("\nWeakest received exchange (sets max_link_loss_db), relative to the face-to-face 1 m level:")
    for attr in ("rx_pwr", "fp_pwr"):
        weakest = min(ex, key=lambda e: getattr(e, attr))
        loss = p1_ref[attr] - getattr(weakest, attr)
        print(f"  {attr}: {getattr(weakest, attr):.1f} dBm in {weakest.folder} at {weakest.true_m:.1f} m "
              f"(anchor {weakest.anchor}); 1 m level {p1_ref[attr]:.1f} dBm -> {loss:.1f} dB below, "
              f"{10 ** (loss / 20):.0f} m in free space")
        # The single weakest exchange can be a fluke: also the 1st percentile.
        p01 = float(np.percentile([getattr(e, attr) for e in ex], 1))
        print(f"          1st percentile {p01:.1f} dBm -> {p1_ref[attr] - p01:.1f} dB below")

    far = max((e for e in ex if e.folder == "corridor"), key=lambda e: e.true_m)
    print(f"\nFarthest received corridor link: {far.true_m:.1f} m (anchor {far.anchor}, {far.file})")

    # Preset values. n = 2: the corridor's first 20 m (most links, mostly
    # weak enough for rx_pwr to be linear) and face to face from 1.5 to 4 m
    # agree with free space; the face-to-face fit with 5 m (one anchor, 5
    # points) and the lab (mostly saturating powers) aren't used. The 1 m
    # level is rx_pwr + 20 n log10(d) face to face over 1.5-4 m, and the
    # link closes at the weakest received exchange, as for dwm3000evb_twr.
    n = 2.0
    ref = [e.rx_pwr + 10 * n * np.log10(e.true_m)
           for e in ex if e.folder == "calibration_anc0" and 1.5 <= e.true_m <= 4.0]
    p1 = float(np.median(ref))
    weakest = min(e.rx_pwr for e in ex)
    print("\nPreset values:")
    print(f"  path_loss_exponent: {n}")
    print(f"  1 m level: {p1:.1f} dBm (rx_pwr + 20 log10 d, face to face 1.5-4 m)")
    print(f"  max_link_loss_db: {p1 - weakest:.1f} (weakest exchange {weakest:.1f} dBm; "
          f"{10 ** ((p1 - weakest) / 20):.0f} m in free space)")


if __name__ == "__main__":
    main()
