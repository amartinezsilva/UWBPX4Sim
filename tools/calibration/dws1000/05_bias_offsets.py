#!/usr/bin/env python3
"""Step 5: received-power bias and the spread of anchor offsets.

The plugin adds a deterministic bias k_P (L - L_P) to every range, with L the
link loss, and a fixed offset per tag-anchor pair drawn once, uniformly from
[bias_min_cm, bias_max_cm]. Same method as the DWM3000EVB preset:

- k_P is the slope of each link's median error against geometric loss
  L = 20 log10(d), with each anchor's mean removed, so the anchor offsets
  don't count. Fitted per environment and combined as the mean weighted by
  the number of links. Only links below max_link_loss_db.
- The offsets are each anchor's median error face to face at 2 m, where
  L_P = 20 log10(2) = 6.0 dB. Their mean is set to zero (an uncalibrated
  antenna delay, see the README); the uniform keeps their spread: half-width
  sqrt(3) x their standard deviation.

Usage: python3 05_bias_offsets.py [path/to/data.zip]
"""

from __future__ import annotations

import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

import dataset

MAX_LINK_LOSS_DB = 30.5  # 02_link_budget.py
REF_DISTANCE_M = 2.0


def link_medians(exchanges):
    grouped = defaultdict(list)
    for e in exchanges:
        grouped[(e.file, e.anchor)].append(e)
    return [{"anchor": a, "loss": 20 * np.log10(rows[0].true_m),
             "err_cm": 100 * float(np.median([e.error_m for e in rows]))}
            for (_, a), rows in grouped.items()]


def slope_within_anchor(links):
    """Slope (cm/dB) of median error against loss, each anchor's mean removed."""
    by_anchor = defaultdict(list)
    for r in links:
        by_anchor[r["anchor"]].append(r)
    x, y = [], []
    for rs in by_anchor.values():
        if len(rs) < 3:
            continue
        mx = np.mean([r["loss"] for r in rs])
        my = np.mean([r["err_cm"] for r in rs])
        x += [r["loss"] - mx for r in rs]
        y += [r["err_cm"] - my for r in rs]
    x, y = np.array(x), np.array(y)
    slope = float(np.sum(x * y) / np.sum(x * x))
    r = float(np.corrcoef(x, y)[0, 1])
    return slope, r, len(x)


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    ex = [e for e in dataset.load(zip_path) if 20 * np.log10(e.true_m) < MAX_LINK_LOSS_DB]

    envs = {
        "face to face (anchor 0)": [e for e in ex if e.folder == "calibration_anc0"],
        "lab": [e for e in ex if e.folder == "lab"],
        "corridor": [e for e in ex if e.folder == "corridor"],
    }
    print("Received-power bias: slope of each link's median error against geometric loss, within anchor")
    print(f"  {'environment':<26} {'links':>5} {'slope cm/dB':>11} {'r':>6}")
    slopes, weights = [], []
    for name, rows in envs.items():
        if name.startswith("face"):
            # One anchor: the slope is simply across the 7 distances.
            links = link_medians(rows)
            x = np.array([r["loss"] for r in links])
            y = np.array([r["err_cm"] for r in links])
            s, r, n = float(np.polyfit(x, y, 1)[0]), float(np.corrcoef(x, y)[0, 1]), len(x)
        else:
            s, r, n = slope_within_anchor(link_medians(rows))
        print(f"  {name:<26} {n:>5} {s:>11.2f} {r:>6.2f}")
        slopes.append(s)
        weights.append(n)
    k_p = float(np.average(slopes, weights=weights))

    print(f"\nAnchor offsets face to face at {REF_DISTANCE_M} m (cm):")
    offsets = {}
    for e in ex:
        if e.folder.startswith("calibration") and e.true_m == REF_DISTANCE_M:
            offsets.setdefault(e.anchor, []).append(100 * e.error_m)
    med = {a: float(np.median(v)) for a, v in sorted(offsets.items())}
    for a, m in med.items():
        print(f"  anchor {a}: {m:6.1f}  (n={len(offsets[a])})")
    vals = np.array(list(med.values()))
    sd = float(np.std(vals, ddof=1))
    half = np.sqrt(3) * sd
    print(f"  mean {vals.mean():.1f} (removed: zero mean), sd {sd:.1f} across the {len(vals)} anchors")

    print("\nPreset values:")
    print(f"  power_bias_cm_per_db: {k_p:.2f}  (link-weighted mean of the slopes)")
    print(f"  power_bias_ref_loss_db: {20 * np.log10(REF_DISTANCE_M):.1f}")
    print(f"  apply_pair_bias: true, bias_min_cm: {-half:.1f}, bias_max_cm: {half:.1f}")


if __name__ == "__main__":
    main()
