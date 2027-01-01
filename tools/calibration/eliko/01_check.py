#!/usr/bin/env python3
"""Step 1: data check of the Eliko run before any replay.

1. Ranges: per anchor-tag pair, count, span, rate, the header stamp against
   the bag's arrival time, duplicates.
2. Ground truth (DLL): rates, gaps, its own covariance; robot heights; the
   UAV's flight phases (DJI height above take-off; flying above
   FLYING_M).
3. Lag: the error's robust sd against a shift of the ground truth in time.
4. Errors (range - true distance, cm), per pair and per phase (UAV on the
   ground or flying; UGV still or moving): median, robust sd, tails beyond
   30 cm from the median, gross errors (1 m or more), short-term noise
   (consecutive ranges of a pair less than 1 s apart, difference / sqrt 2).
5. The error against distance loss L_d = 20 log10 d within each pair.
6. Offsets: each pair's median, split into anchor and tag terms by least
   squares.
7. Bodies on the line: for the tags, whether the UAV's centre is ahead of
   the tag along the line to the anchor (s > 0) and the line's elevation in
   the UAV's body frame, as on MILUV; for the anchors, the same with the
   UGV's centre. Long share (more than 30 cm over the pair's median) on each
   side.

Output: build/01_check.txt (redirect). Runs inside the container.
Usage: python3 01_check.py [bag]
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import dataset

FLYING_M = 0.3
MOVING_MPS = 0.05
LONG_CM = 30.0


def rsd(x):
    x = np.asarray(x, float)
    return 1.4826 * np.median(np.abs(x - np.median(x))) if len(x) else np.nan


def speed(run, robot, t):
    a, _ = run.pose_at(robot, t - 0.25)
    b, _ = run.pose_at(robot, t + 0.25)
    return np.linalg.norm(b - a, axis=1) / 0.5


def short_term(t, e):
    o = np.argsort(t)
    dt, de = np.diff(t[o]), np.diff(e[o])
    k = dt < 1.0
    return rsd(de[k]) / np.sqrt(2) if k.sum() > 10 else np.nan


def stats(label, e, t=None):
    if len(e) < 10:
        return f"  {label:<30} n {len(e):5d}"
    m = np.median(e)
    st = f"  short {short_term(t, e):5.2f}" if t is not None else ""
    return (f"  {label:<30} n {len(e):5d}  median {m:+7.1f}  robust sd {rsd(e):6.2f}{st}  "
            f"tails>30 {np.mean(np.abs(e - m) > LONG_CM) * 100:5.1f} %  gross {np.mean(np.abs(e - m) >= 100) * 100:4.1f} %")


def side(run, node, other, t):
    """(s, elevation deg) of the line from node to other, against node's own robot."""
    robot = "ugv" if node in dataset.ANCHORS else "uav"
    pos, rot = run.pose_at(robot, t)
    p = run.position_of(node, t)
    u = run.position_of(other, t) - p
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    s = np.sum((pos - p) * u, 1)
    u_body = np.einsum("nji,nj->ni", rot, u)
    return s, np.degrees(np.arcsin(np.clip(u_body[:, 2], -1, 1)))


def main():
    bag = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_BAG
    run = dataset.load(bag)
    pairs = sorted({(a, g) for a, g in zip(run.anchor, run.tag)})
    print(f"Eliko run: {len(run.t)} ranges, {len(pairs)} anchor-tag pairs, "
          f"{run.t.min() - run.ugv[0, 0]:+.1f} to {run.t.max() - run.ugv[0, 0]:+.1f} s after the first UGV pose\n")

    print("1. Ranges per pair:")
    lat = run.t_bag - run.t
    for a, g in pairs:
        k = (run.anchor == a) & (run.tag == g)
        tt = np.sort(run.t[k])
        dup = np.sum(np.diff(tt) == 0)
        print(f"  A{a} T{g}: n {k.sum():4d}  span {tt[0] - run.t.min():6.1f}-{tt[-1] - run.t.min():6.1f} s  "
              f"rate {k.sum() / (tt[-1] - tt[0]):4.2f} Hz  median gap {np.median(np.diff(tt)):.2f} s  duplicates {dup}")
    print(f"  arrival - stamp: median {np.median(lat) * 1000:.0f} ms, 5-95 % {np.percentile(lat, 5) * 1000:.0f} to "
          f"{np.percentile(lat, 95) * 1000:.0f} ms")
    per_msg = np.unique(run.t, return_counts=True)[1]
    print(f"  ranges per DistancesList message: {np.bincount(per_msg)[1:].tolist()} (count of messages with 1, 2, ...)\n")

    print("2. Ground truth (DLL):")
    for robot in ("ugv", "uav"):
        tr = getattr(run, robot)
        gaps = np.diff(tr[:, 0])
        sd_xy = np.sqrt(np.median(tr[:, 9] + tr[:, 10]) / 2)
        print(f"  {robot}: n {len(tr)}  rate {len(tr) / (tr[-1, 0] - tr[0, 0]):.1f} Hz  gaps > 0.3 s: {np.sum(gaps > 0.3)} "
              f"(max {gaps.max():.2f} s)  z {np.percentile(tr[:, 3], 5):.2f} to {np.percentile(tr[:, 3], 95):.2f} m  "
              f"covariance sd x/y (median) {100 * sd_xy:.1f} cm  sd z {100 * np.sqrt(np.median(tr[:, 10])):.1f} cm")
    h = run.height
    print(f"  UAV height above take-off: {h[:, 1].min():.2f} to {h[:, 1].max():.2f} m; flight status values "
          f"{sorted(set(run.status[:, 1].astype(int).tolist()))}")
    h_at = np.interp(run.t_bag, h[:, 0], h[:, 1])
    flying = h_at > FLYING_M
    ugv_moving = speed(run, "ugv", run.t) > MOVING_MPS
    uav_speed = speed(run, "uav", run.t)
    print(f"  ranges with the UAV flying (height > {FLYING_M} m): {flying.mean() * 100:.0f} %; UGV moving "
          f"(> {MOVING_MPS} m/s): {ugv_moving.mean() * 100:.0f} %; UAV speed median {np.median(uav_speed[flying]):.2f} m/s "
          f"flying\n")

    truth = run.true_range_cm()
    e = run.range_cm - truth
    print(f"   true distance {truth.min() / 100:.1f} to {truth.max() / 100:.1f} m (median {np.median(truth) / 100:.1f})\n")

    print("3. Lag (shift of the ground truth; + = truth later):")
    best = None
    for shift in np.arange(-0.5, 0.51, 0.05):
        es = run.range_cm - run.true_range_cm(shift_s=shift)
        v = np.mean([rsd(es[(run.anchor == a) & (run.tag == g)]) for a, g in pairs])
        best = min(best or (v, shift), (v, shift))
        print(f"  {shift:+.2f} s: mean per-pair robust sd {v:.2f} cm")
    print(f"  best {best[1]:+.2f} s ({best[0]:.2f} cm)\n")

    print("4. Errors (no shift):")
    print(stats("all", e, run.t))
    for label, m in (("UAV on the ground", ~flying), ("UAV flying", flying),
                     ("flying, UGV still", flying & ~ugv_moving), ("flying, UGV moving", flying & ugv_moving),
                     ("ground, UGV still", ~flying & ~ugv_moving)):
        print(stats(label, e[m], run.t[m]))
    print(" per pair, UAV flying:")
    for a, g in pairs:
        k = (run.anchor == a) & (run.tag == g) & flying
        print(stats(f"A{a} T{g}", e[k], run.t[k]))
    print(" per pair, UAV on the ground:")
    for a, g in pairs:
        k = (run.anchor == a) & (run.tag == g) & ~flying
        print(stats(f"A{a} T{g}", e[k], run.t[k]))

    print("\n5. Error against L_d = 20 log10 d within pair (cm/dB), UAV flying:")
    ld = 20 * np.log10(np.maximum(truth / 100, 1.0))
    slopes = []
    for a, g in pairs:
        k = (run.anchor == a) & (run.tag == g) & flying
        if k.sum() > 30 and np.ptp(ld[k]) > 2:
            c = np.polyfit(ld[k], e[k], 1)[0]
            slopes.append(c)
            print(f"  A{a} T{g}: {c:+.2f} cm/dB over {np.ptp(ld[k]):.1f} dB")
    if slopes:
        print(f"  median {np.median(slopes):+.2f} cm/dB")

    print("\n6. Offsets (pair medians, all ranges), anchor + tag by least squares:")
    med = {p: np.median(e[(run.anchor == p[0]) & (run.tag == p[1])]) for p in pairs}
    anchors, tags = sorted({a for a, _ in pairs}), sorted({g for _, g in pairs})
    X = np.zeros((len(pairs), len(anchors) + len(tags)))
    for i, (a, g) in enumerate(pairs):
        X[i, anchors.index(a)] = 1
        X[i, len(anchors) + tags.index(g)] = 1
    y = np.array([med[p] for p in pairs])
    sol = np.linalg.lstsq(X, y, rcond=None)[0]
    tag_mean = sol[len(anchors):].mean()
    sol[:len(anchors)] += tag_mean
    sol[len(anchors):] -= tag_mean               # tags centred on zero, the mean in the anchors
    print("  pair medians: " + ", ".join(f"A{a[-4:]}T{g[-4:]} {med[(a, g)]:+.1f}" for a, g in pairs))
    print("  anchors: " + ", ".join(f"{a} {v:+.1f}" for a, v in zip(anchors, sol)) + f"  (sd {np.std(sol[:len(anchors)], ddof=1):.1f})")
    print("  tags (centred): " + ", ".join(f"{g} {v:+.1f}" for g, v in zip(tags, sol[len(anchors):])))
    print(f"  mean of pair medians {y.mean():+.1f} cm; pair medians sd {y.std(ddof=1):.1f}; residual sd "
          f"{np.std(y - X @ np.linalg.lstsq(X, y, rcond=None)[0], ddof=1):.1f}")

    print("\n7. Bodies on the line (long: more than 30 cm over the pair's median), UAV flying:")
    e_rel = e - np.array([med[(a, g)] for a, g in zip(run.anchor, run.tag)])
    for who, nodes, others in (("tag, UAV centre", run.tag, run.anchor), ("anchor, UGV centre", run.anchor, run.tag)):
        s = np.empty(len(e)); el = np.empty(len(e))
        for a, g in pairs:
            k = (run.anchor == a) & (run.tag == g)
            node, other = (g, a) if who.startswith("tag") else (a, g)
            s[k], el[k] = side(run, node, other, run.t[k])
        for label, m in (("behind", s < 0), ("in front", s > 0)):
            k = flying & m
            print(f"  {who} {label:<9} n {k.sum():5d}  long {np.mean(e_rel[k] > LONG_CM) * 100:5.1f} %  "
                  f"robust sd {rsd(e_rel[k]):5.2f}  median {np.median(e_rel[k]):+5.1f}")
        if who.startswith("tag"):
            for lo, hi in ((-90, -30), (-30, -15), (-15, -5), (-5, 5), (5, 15), (15, 30), (30, 90)):
                k = flying & (s > 0) & (el >= lo) & (el < hi)
                if k.sum() >= 30:
                    print(f"    in front, elevation {lo:+3d} to {hi:+3d} deg: n {k.sum():5d}  long "
                          f"{np.mean(e_rel[k] > LONG_CM) * 100:5.1f} %  robust sd {rsd(e_rel[k]):5.2f}")


if __name__ == "__main__":
    main()
