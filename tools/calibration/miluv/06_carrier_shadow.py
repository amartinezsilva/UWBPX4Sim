#!/usr/bin/env python3
"""Step 6: the shape of the drone-side effect (01_check.py), to design a term for it.

Per tag-anchor range: s, how far along the line from the tag to the anchor
the drone's centre lies (negative: behind the tag), and r, how close the
line passes to the centre; the line's elevation in the drone's body frame;
the tag's speed and height. Errors are taken against each pair's median over
its clear flying samples (centre behind the tag, s < 0), so a bin's median
is the shift the drone side adds.

1. Flying, by closest approach r: shift, robust sd, tails beyond 30 cm, and
   quantiles (is it a shifted, wider core or a mixture?).
2. Flying, line through the drone (r below R_IN), by elevation in the body
   frame, by speed, and by link length.
3. On the ground, by r (motors presumably idle or off).
4. Tag-tag links: neither, one or both ends with the line through their own
   drone.

Flights as in 04_replay.py, plus their ground segments.

Usage: python3 06_carrier_shadow.py [miluv_root]   (default ~/datasets/miluv)
"""

from __future__ import annotations

import sys
from importlib import import_module
from pathlib import Path

import numpy as np

import dataset

chk = import_module("01_check")
rp = import_module("04_replay")
rsd = chk.rsd
R_BINS = (0.0, 0.03, 0.06, 0.09, 0.12, 0.15, 0.20, 0.25, 9.0)
R_IN = 0.09


def side(exp, tag, other_pos, t):
    """(s, r, elevation deg in the tag's body frame) of the line from the tag to other_pos."""
    pos, rot = exp.pose_at(exp.robot_of(tag), t)
    p = pos + rot @ np.asarray(exp.arms[int(tag)], float)
    u = other_pos - p
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    v = pos - p
    s = np.sum(v * u, 1)
    r = np.linalg.norm(v - s[:, None] * u, axis=1)
    u_body = np.einsum("nji,nj->ni", rot, u)          # R^T u
    elev = np.degrees(np.arcsin(np.clip(u_body[:, 2], -1, 1)))
    return s, r, elev, p


def collect(root):
    rows = {k: [] for k in ("e", "s", "r", "elev", "speed", "fly", "dist", "key")}
    tt = {k: [] for k in ("e", "n_in", "fly", "key")}
    for env, name in rp.flights(root):
        exp = dataset.load(name, root)
        c = lambda k: dataset.column(exp, k)
        t, fr, to = c("timestamp"), c("from_id"), c("to_id")
        e = 100 * (c("range_raw") - c("gt_range"))
        anchors = list(exp.anchors)
        ta = np.isin(fr, anchors) | np.isin(to, anchors)
        tag = np.where(np.isin(fr, anchors), to, fr)
        oth = np.where(np.isin(fr, anchors), fr, to)
        p_oth = chk.positions(exp, oth, t)
        s = np.empty(len(t)); r = np.empty(len(t)); el = np.empty(len(t)); p_tag = np.empty((len(t), 3))
        for g in np.unique(tag):
            k = tag == g
            s[k], r[k], el[k], p_tag[k] = side(exp, g, p_oth[k], t[k])
        speed = chk.speeds(exp, tag, t)
        fly = p_tag[:, 2] > rp.FLYING_Z_M
        key = np.array([f"{name}/{int(a)}-{int(b)}" for a, b in zip(np.minimum(fr, to), np.maximum(fr, to))])
        # reference: each pair's median over its clear flying samples
        ref = {}
        for kk in np.unique(key):
            m = (key == kk) & fly & (s < 0)
            if m.sum() >= 10:
                ref[kk] = np.median(e[m])
        ok = np.array([kk in ref for kk in key])
        e_rel = np.where(ok, e - np.array([ref.get(kk, 0.0) for kk in key]), np.nan)
        sel = ta & ok
        for k_, v in (("e", e_rel), ("s", s), ("r", r), ("elev", el), ("speed", speed), ("fly", fly),
                      ("dist", c("gt_range")), ("key", key)):
            rows[k_].append(v[sel])
        # tag-tag: the line through each end's own drone; reference: neither end through its drone
        idx = np.flatnonzero(~ta)
        if len(idx):
            n_in = ((s[idx] > 0) & (r[idx] < R_IN)).astype(int)
            for g in np.unique(oth[idx]):
                k = oth[idx] == g
                so, ro, _, _ = side(exp, g, p_tag[idx][k], t[idx][k])
                n_in[k] += ((so > 0) & (ro < R_IN)).astype(int)
            fly2 = fly[idx] & (chk.positions(exp, oth[idx], t[idx])[:, 2] > rp.FLYING_Z_M)
            e_tt = np.full(len(idx), np.nan)
            for kk in np.unique(key[idx]):
                k = key[idx] == kk
                m = k & fly2 & (n_in == 0)
                if m.sum() >= 10:
                    e_tt[k] = e[idx][k] - np.median(e[idx][m])
            ok_tt = np.isfinite(e_tt)
            tt["e"].append(e_tt[ok_tt]); tt["n_in"].append(n_in[ok_tt]); tt["fly"].append(fly2[ok_tt])
            tt["key"].append(key[idx][ok_tt])
    return ({k: np.concatenate(v) for k, v in rows.items()},
            {k: np.concatenate(v) for k, v in tt.items()} if tt["e"] else None)


def line(label, e):
    q = np.percentile(e, [10, 25, 50, 75, 90, 95])
    return (f"  {label:<26} n {len(e):>6}  shift {np.median(e):+6.1f}  robust sd {rsd(e):5.2f}  "
            f"tails>30 {np.mean(np.abs(e - np.median(e)) > 30) * 100:5.1f} %  long>30 {np.mean(e > 30) * 100:5.1f} %  "
            f"quantiles 10/25/50/75/90/95: " + " / ".join(f"{x:+.0f}" for x in q))


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_DIR
    d, tt = collect(root)
    fly, behind = d["fly"], d["s"] < 0
    print(f"{len(d['e'])} tag-anchor ranges, {fly.sum()} flying. Errors in cm against each pair's clear flying median.\n")

    print("1. Flying, by closest approach of the line to the drone's centre:")
    print(line("centre behind the tag", d["e"][fly & behind]))
    for lo, hi in zip(R_BINS[:-1], R_BINS[1:]):
        k = fly & ~behind & (d["r"] >= lo) & (d["r"] < hi)
        if k.sum() > 100:
            print(line(f"r {lo:.2f}-{hi:.2f} m" if hi < 5 else f"r above {lo:.2f} m", d["e"][k]))

    inside = fly & ~behind & (d["r"] < R_IN)
    print(f"\n2. Flying, line through the drone (r below {R_IN} m):")
    print(" by elevation of the line in the body frame (+: towards the drone's top):")
    for lo, hi in ((-90, -30), (-30, -15), (-15, -5), (-5, 5), (5, 15), (15, 30), (30, 90)):
        for name, m in (("through", inside), ("clear", fly & behind)):
            k = m & (d["elev"] >= lo) & (d["elev"] < hi)
            if k.sum() > 100:
                print(line(f"{name}, {lo:+d} to {hi:+d} deg", d["e"][k]))
    print(" by speed:")
    for lo, hi in ((0, 0.1), (0.1, 0.5), (0.5, 1.0), (1.0, 9.0)):
        k = inside & (d["speed"] >= lo) & (d["speed"] < hi)
        if k.sum() > 100:
            print(line(f"{lo:.1f}-{hi:.1f} m/s", d["e"][k]))
    print(" by link length:")
    for lo, hi in ((0, 2), (2, 3), (3, 4), (4, 5), (5, 6), (6, 9)):
        k = inside & (d["dist"] >= lo) & (d["dist"] < hi)
        if k.sum() > 100:
            print(line(f"{lo}-{hi} m", d["e"][k]))

    print("\n3. On the ground (tag below 0.3 m), by closest approach:")
    g = ~fly
    print(line("centre behind the tag", d["e"][g & behind]))
    for lo, hi in ((0, R_IN), (R_IN, 0.2), (0.2, 9.0)):
        k = g & ~behind & (d["r"] >= lo) & (d["r"] < hi)
        if k.sum() > 100:
            print(line(f"r {lo:.2f}-{hi:.2f} m" if hi < 5 else f"r above {lo:.2f} m", d["e"][k]))

    if tt is not None:
        print(f"\n4. Tag-tag links, both drones flying, by how many ends have the line through their own drone (r below {R_IN} m):")
        for n in (0, 1, 2):
            k = tt["fly"] & (tt["n_in"] == n)
            if k.sum() > 100:
                print(line(f"{n} end(s)", tt["e"][k]))


if __name__ == "__main__":
    main()
