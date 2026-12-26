#!/usr/bin/env python3
"""Step 8: first-path power on the drone side, as evidence for the carrier shadow.

Evidence for the simplification round (tools/calibration/ablation/evidence.md,
"Gaps the recorded radio data can still fill", item 2), not a calibration
step: no preset value comes from it.

The question: when a tag's own drone is on the line to the anchor, is the
direct path weakened (a first-path loss, the physics the metal detour also
stands for), and do the long readings come with it? Or do they come with a
strong first path, i.e. the receiver locking on another path?

Per tag-anchor range, as in 06_carrier_shadow.py: s (where the drone's centre
lies along the line; negative behind the tag), r (closest approach of the line
to the centre), the line's elevation in the body frame. First-path power is
the mean of both ends' estimates (fpp1, fpp2), plus L = 20 log10 d so distance
doesn't count; both the error and fpp + L are taken against each pair's
median over its clear flying samples (s < 0).

1. Flying, by geometry: clear, line through the drone (r < R_IN), drone in
   front but the line missing it: first-path change, share of long readings.
2. Line through the drone, flying: first-path change of the long readings
   (> 30 cm over the clear median) against the others.
3. By elevation, through and in front: does the first-path change follow
   the long share?
4. On the ground (motors idle or off), by geometry.

Flights as in 04_replay.py, plus their ground segments.

Usage: python3 08_first_path.py [miluv_root]   (default ~/datasets/miluv)
"""

from __future__ import annotations

import sys
from importlib import import_module
from pathlib import Path

import numpy as np
from scipy import stats

import dataset

chk = import_module("01_check")
rp = import_module("04_replay")
cs = import_module("06_carrier_shadow")
R_IN = cs.R_IN
LONG_CM = 30.0
MIN_CLEAR = 10


def collect(root):
    out = {k: [] for k in ("e", "f", "s", "r", "elev", "fly")}
    for env, name in rp.flights(root):
        exp = dataset.load(name, root)
        c = lambda k: dataset.column(exp, k)
        t, fr, to = c("timestamp"), c("from_id"), c("to_id")
        d = c("gt_range")
        e = 100 * (c("range_raw") - d)
        fppL = (c("fpp1") + c("fpp2")) / 2 + 20 * np.log10(np.maximum(d, 1e-3))
        anchors = list(exp.anchors)
        ta = np.isin(fr, anchors) | np.isin(to, anchors)
        tag = np.where(np.isin(fr, anchors), to, fr)
        oth = np.where(np.isin(fr, anchors), fr, to)
        p_oth = chk.positions(exp, oth, t)
        s = np.empty(len(t)); r = np.empty(len(t)); el = np.empty(len(t)); z = np.empty(len(t))
        for g in np.unique(tag[ta]):
            k = ta & (tag == g)
            s[k], r[k], el[k], p = cs.side(exp, g, p_oth[k], t[k])
            z[k] = p[:, 2]
        fly = z > rp.FLYING_Z_M
        key = np.array([f"{int(a)}-{int(b)}" for a, b in zip(np.minimum(fr, to), np.maximum(fr, to))])
        good = ta & np.isfinite(e) & np.isfinite(fppL)
        for kk in np.unique(key[good]):
            k = good & (key == kk)
            clear = k & fly & (s < 0)
            if clear.sum() < MIN_CLEAR:
                continue
            for name_, v in (("e", e[k] - np.median(e[clear])), ("f", fppL[k] - np.median(fppL[clear])),
                             ("s", s[k]), ("r", r[k]), ("elev", el[k]), ("fly", fly[k])):
                out[name_].append(v)
    return {k: np.concatenate(v) for k, v in out.items()}


def line(label, e, f):
    lng = e > LONG_CM
    fl = f"{np.median(f[lng]):+5.1f}" if lng.sum() >= 20 else "    -"
    fn = f"{np.median(f[~lng]):+5.1f}" if (~lng).sum() >= 20 else "    -"
    return (f"  {label:<28} n {len(e):>6}  long {100 * lng.mean():5.1f} %  first path {np.median(f):+5.1f} dB "
            f"[{np.percentile(f, 25):+5.1f}, {np.percentile(f, 75):+5.1f}]  long {fl}  others {fn}")


def classes(d, m):
    behind = d["s"] < 0
    through = ~behind & (d["r"] < R_IN)
    front = ~behind & (d["r"] >= R_IN)
    return (("clear (drone behind the tag)", m & behind), ("line through the drone", m & through),
            ("drone in front, line misses", m & front))


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_DIR
    d = collect(root)
    fly = d["fly"]
    print(f"{len(d['e'])} tag-anchor ranges with first-path power, {fly.sum()} flying. Error (cm) and first-path"
          f"\npower + L (dB) against each pair's clear flying median; long: more than {LONG_CM:.0f} cm over it.")

    print("\n1. Flying, by geometry (first path: median [quartiles]; then the medians of long and other readings):")
    for label, k in classes(d, fly):
        print(line(label, d["e"][k], d["f"][k]))

    print(f"\n2. Line through the drone, flying: long readings against the others")
    k = fly & (d["s"] >= 0) & (d["r"] < R_IN)
    lng = d["e"][k] > LONG_CM
    if lng.sum() and (~lng).sum():
        u = stats.mannwhitneyu(d["f"][k][lng], d["f"][k][~lng])
        rho = stats.spearmanr(d["e"][k], d["f"][k])[0]
        print(f"  first path, long {np.median(d['f'][k][lng]):+.1f} dB against others {np.median(d['f'][k][~lng]):+.1f} dB "
              f"(Mann-Whitney p {u.pvalue:.1e}); Spearman of error and first path over all {rho:+.2f}")
    for label, kk in classes(d, fly):
        if kk.sum() > 100:
            print(f"  {label:<28} Spearman(error, first path) {stats.spearmanr(d['e'][kk], d['f'][kk])[0]:+.2f}")

    print("\n3. Flying, by elevation of the line in the body frame (+: towards the drone's top):")
    for lo, hi in ((-90, -15), (-15, -5), (-5, 5), (5, 15), (15, 30), (30, 90)):
        for label, k in classes(d, fly):
            kk = k & (d["elev"] >= lo) & (d["elev"] < hi)
            if kk.sum() > 100:
                print(line(f"{lo:+d} to {hi:+d} deg, {label.split(' (')[0]}", d["e"][kk], d["f"][kk]))

    print("\n4. On the ground (tag below 0.3 m), by geometry:")
    for label, k in classes(d, ~fly):
        if k.sum() > 100:
            print(line(label, d["e"][k], d["f"][k]))


if __name__ == "__main__":
    main()
