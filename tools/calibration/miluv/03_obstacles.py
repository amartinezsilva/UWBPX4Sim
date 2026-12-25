#!/usr/bin/env python3
"""Step 3: does an obstacle's range shift follow its received-power drop?

MILUV puts wood, acrylic plastic and polystyrene in front of anchors 4, 3
and 1 (paper, Sections 4.2 and 7.2: they "mainly disrupt the LOS" of those
anchors; sizes, thicknesses and distances aren't given). Each obstacle run
is compared with an obstacle-free run of the same kind:
- static: cirObstaclesOneTag_1_static_0 against cirOneTag_1_static_0 (tag 10,
  constellation 0, the drone still; the tag moved by about 22 cm);
- flight: obstacles_1_random3_0b and cirObstacles_1_random3_0 against
  default_1_random3_0 (one drone, trajectory random3; constellation 0b moves
  the anchors by under 10 cm from 0). Flying links with the drone behind
  the tag only (cos below -0.5, 01_check.py), so the drone's own side
  doesn't mix in.

Per tag-anchor pair: the change in median raw error (range_raw - gt_range,
so distance changes are accounted for) and in median first-path power
normalised by distance (fpp + L, L = 20 log10 d), obstacle run minus
reference. Anchors 0, 2 and 5 are unblocked controls. A received-power bias
of k_P = 1 cm/dB predicts a shift of -k_P times the power change.

Usage: python3 03_obstacles.py [miluv_root]   (default ~/datasets/miluv)
"""

from __future__ import annotations

import sys
from importlib import import_module
from pathlib import Path

import numpy as np

import dataset

chk = import_module("01_check")
rsd = chk.rsd
BLOCKED = {1: "polystyrene", 3: "acrylic", 4: "wood"}
CASES = (
    ("static", "cirObstaclesOneTag_1_static_0", "cirOneTag_1_static_0"),
    ("flight", "obstacles_1_random3_0b", "default_1_random3_0"),
    ("flight (CIR run)", "cirObstacles_1_random3_0", "default_1_random3_0"),
)


def pairs(name, root, flight):
    """{(tag, anchor): (errors m, fpp + L dB)} of one experiment."""
    exp = dataset.load(name, root)
    c = lambda n: dataset.column(exp, n)
    t, fr, to = c("timestamp"), c("from_id"), c("to_id")
    e = c("range_raw") - c("gt_range")
    fppL = (c("fpp1") + c("fpp2")) / 2 + 20 * np.log10(c("gt_range"))
    anchors = list(exp.anchors)
    ta = np.isin(fr, anchors) | np.isin(to, anchors)
    tag = np.where(np.isin(fr, anchors), to, fr)
    anc = np.where(np.isin(fr, anchors), fr, to)
    keep = ta & np.isfinite(e) & np.isfinite(fppL)
    if flight:
        p_tag = chk.positions(exp, tag, t)
        p_anc = chk.positions(exp, anc, t)
        p_ctr = np.empty_like(p_tag)
        for g in np.unique(tag):
            k = tag == g
            p_ctr[k] = exp.pose_at(exp.robot_of(g), t[k])[0]
        u, v = p_anc - p_tag, p_ctr - p_tag
        cos = np.sum(u * v, 1) / np.linalg.norm(u, axis=1) / np.linalg.norm(v, axis=1)
        keep &= (p_tag[:, 2] > chk.FLYING_Z_M) & (cos < -0.5)
    out = {}
    for g, a in set(zip(tag[keep], anc[keep])):
        k = keep & (tag == g) & (anc == a)
        if k.sum() >= 20:
            out[(int(g), int(a))] = (e[k], fppL[k])
    return out


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_DIR
    summary = []
    for label, obst, ref in CASES:
        flight = label != "static"
        po, pr = pairs(obst, root, flight), pairs(ref, root, flight)
        print(f"\n{label}: {obst} against {ref}")
        print("  tag  anchor              n obst / ref   shift cm   power change dB   predicted by 1 cm/dB   "
              "robust sd obst / ref cm   tails>30cm obst / ref %")
        for key in sorted(set(po) & set(pr)):
            (eo, fo), (er, fr_) = po[key], pr[key]
            shift = (np.median(eo) - np.median(er)) * 100
            dp = np.median(fo) - np.median(fr_)
            tail = lambda x: np.mean(np.abs(x - np.median(x)) > 0.3) * 100
            what = BLOCKED.get(key[1], "control")
            print(f"  {key[0]:>3}  {key[1]} {what:<12} {len(eo):>6} / {len(er):<6}  {shift:+7.1f}   {dp:+7.1f}          "
                  f"{-dp:+6.1f}              {rsd(eo) * 100:5.2f} / {rsd(er) * 100:5.2f}          "
                  f"{tail(eo):4.1f} / {tail(er):4.1f}")
            summary.append((label, what, shift, dp))
    print("\nSummary, mean over pairs (shift cm, power change dB), blocked minus controls:")
    for label in dict.fromkeys(s[0] for s in summary):
        rows = [s for s in summary if s[0] == label]
        ctrl = [s for s in rows if s[1] == "control"]
        cs, cp = np.mean([s[2] for s in ctrl]), np.mean([s[3] for s in ctrl])
        print(f"  {label}: controls {cs:+.1f} cm, {cp:+.1f} dB")
        for m in BLOCKED.values():
            b = [s for s in rows if s[1] == m]
            if b:
                s_, p_ = np.mean([x[2] for x in b]) - cs, np.mean([x[3] for x in b]) - cp
                print(f"    {m:<12} shift {s_:+6.1f} cm, power {p_:+5.1f} dB -> 1 cm/dB predicts {-p_:+5.1f} cm")


if __name__ == "__main__":
    main()
