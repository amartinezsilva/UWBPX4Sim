#!/usr/bin/env python3
"""Step 8: the error field in UTIL's LOS flights, and whether it turns with the tag.

A diagnostic on the real flights only (no replay), the TDOA counterpart of
tools/calibration/lps_twr/04_error_field.py. Residual: each ring pair's
TDOA error, minus its (flight, pair) median, winsorised at 3 robust sd.

Automatic LOS flights (yaw held within about 2 deg): constellations 1-3,
trials 1-6, and constellation 4, trial 1 (three trajectories). Reported:
- correlation of two residuals of one pair in one flight, binned jointly by
  time lag and the distance travelled between them;
- repeatability of 0.15 m cell means between flights of one constellation
  (same pair, different pairs, same pair with the cell 1 m off);
- spatial correlation of cell means between flights, by cell separation.

Manual flights (trial 7: constellation 3 manual 1-2, constellation 4
manual 1-3; yaw spans 42-65 deg, tilt up to about 20 deg): the automatic
flights' mean per (constellation, pair, cell) is the map. The manual samples
in mapped cells are grouped by |yaw| and by tilt; per group, the correlation
of their cell means with the map, and the variance the map leaves. A field
fixed in space matches at every yaw; the tag antenna's pattern (fixed in the
body frame) would match less as |yaw| grows. Tilt goes with acceleration,
so it is reported separately.

Controls: each automatic flight against the map of the others (what a
matching field looks like with this method); each manual flight against the
automatic map; manual flights against each other, by the yaw difference
between the two flights in a shared cell (a field that turns with the tag
would agree less as the difference grows).

Usage: python3 08_error_field.py [path/to/util/dataset]   (in the container)
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import dataset

AUTO = ([f"const{c}-trial{t}-tdoa2" for c in (1, 2, 3) for t in range(1, 7)]
        + [f"const4-trial1-tdoa2-traj{j}" for j in (1, 2, 3)])
MANUAL = ["const3-trial7-tdoa2-manual1", "const3-trial7-tdoa2-manual2",
          "const4-trial7-tdoa2-manual1", "const4-trial7-tdoa2-manual2", "const4-trial7-tdoa2-manual3"]
CELL_M = 0.15
FLYING_Z_M = 0.3
DT = [0, 0.15, 0.3, 0.6, 1.0, 2.0, 4.0]
DS = [0, 0.05, 0.1, 0.2, 0.4, 0.8, 1.6, 3.2]
SEP = [0, 0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0]
YAW_BINS = [0, 5, 15, 30, 90]
TILT_BINS = [0, 5, 10, 15, 40]


def euler(q):
    x, y, z, w = q.T
    yaw = np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    tilt = np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1))       # body z against world z
    return np.degrees(yaw), np.degrees(tilt)


def series(f):
    """[(pair, t, s, residual, position, yaw, tilt)] per ring pair, flying only."""
    cum = np.r_[0, np.cumsum(np.linalg.norm(np.diff(f.track[:, 1:], axis=0), axis=1))]
    yaw, tilt = euler(f.attitude[:, 1:])
    out = []
    for pair, rows in f.tdoa.items():
        if pair[1] != (pair[0] + 1) % 8:
            continue
        t = rows[:, 0]
        ok = (t >= f.track[0, 0]) & (t <= f.track[-1, 0])
        t, v = t[ok], rows[ok, 1]
        p = f.tag_at(t)
        fly = p[:, 2] > FLYING_Z_M
        t, v, p = t[fly], v[fly], p[fly]
        if len(t) < 50:
            continue
        e = 100 * (v - f.truth_m(pair, t))
        e -= np.median(e)
        sd = 1.4826 * np.median(np.abs(e))
        out.append((pair, t, np.interp(t, f.track[:, 0], cum), np.clip(e, -3 * sd, 3 * sd), p,
                    np.interp(t, f.attitude[:, 0], yaw), np.interp(t, f.attitude[:, 0], tilt)))
    return out


def cell_means(p, r, min_n=3):
    keys = np.floor(p / CELL_M).astype(int)
    out = {}
    for key in {tuple(k) for k in keys}:
        sel = np.all(keys == key, axis=1)
        if sel.sum() >= min_n:
            out[key] = (r[sel].mean(), int(sel.sum()))
    return out


def q(v):
    v = [x for x in v if np.isfinite(x)]
    if not v:
        return "n 0"
    return f"n {len(v):>4}  median {np.median(v):+.2f}  [{np.percentile(v, 10):+.2f}, {np.percentile(v, 90):+.2f}] (10-90 %)"


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ROOT
    auto = {n: series(dataset.load_flight(n, root)) for n in AUTO}
    manual = {n: series(dataset.load_flight(n, root)) for n in MANUAL}
    const = lambda name: name.split("-")[0]  # noqa: E731

    # A. time lag against travel
    allr = np.concatenate([x[3] for v in auto.values() for x in v])
    var = np.mean(allr ** 2)
    num = np.zeros((len(DT) - 1, len(DS) - 1)); cnt = np.zeros_like(num)
    for v in auto.values():
        for _, t, s, r, *_ in v:
            for k in range(1, 400):
                if k >= len(t):
                    break
                dt, ds = t[k:] - t[:-k], s[k:] - s[:-k]
                m = dt < DT[-1]
                if not m.any():
                    break
                i, j = np.digitize(dt[m], DT) - 1, np.digitize(ds[m], DS) - 1
                g = (j >= 0) & (j < len(DS) - 1)
                np.add.at(num, (i[g], j[g]), (r[k:] * r[:-k])[m][g]); np.add.at(cnt, (i[g], j[g]), 1)
    print("Automatic LOS flights: correlation by time lag (rows, s) and travel between the samples (columns, m); "
          "n < 2000 as '.'")
    print("  dt \\ ds     " + " ".join(f"{DS[j]:>4.2f}-{DS[j + 1]:<4.2f}" for j in range(len(DS) - 1)))
    for i in range(len(DT) - 1):
        print(f"  {DT[i]:>4.2f}-{DT[i + 1]:<4.2f}  " + " ".join(
            f"{num[i, j] / cnt[i, j] / var:>+9.2f}" if cnt[i, j] >= 2000 else f"{'.':>9}" for j in range(len(DS) - 1)))

    # B. repeatability between flights of one constellation
    cells = {(n, x[0]): cell_means(x[4], x[3]) for n, v in auto.items() for x in v}
    keys = list(cells)
    same, other, shifted = [], [], []
    off = int(round(1.0 / CELL_M))
    for a in range(len(keys)):
        for b in range(a + 1, len(keys)):
            (n1, p1), (n2, p2) = keys[a], keys[b]
            if n1 == n2 or const(n1) != const(n2):
                continue
            c1, c2 = cells[keys[a]], cells[keys[b]]
            shared = [k for k in c1 if k in c2]
            if len(shared) >= 10:
                v = np.array([(c1[k][0], c2[k][0]) for k in shared])
                (same if p1 == p2 else other).append(np.corrcoef(v[:, 0], v[:, 1])[0, 1])
            if p1 == p2:
                sh = [(k, (k[0] + off, k[1], k[2])) for k in c1 if (k[0] + off, k[1], k[2]) in c2]
                if len(sh) >= 10:
                    w = np.array([(c1[k][0], c2[k2][0]) for k, k2 in sh])
                    shifted.append(np.corrcoef(w[:, 0], w[:, 1])[0, 1])
    print(f"\nRepeatability of {CELL_M} m cell means between automatic flights of one constellation:")
    print(f"  same pair:                {q(same)}")
    print(f"  different pairs:          {q(other)}")
    print(f"  same pair, cell 1 m off:  {q(shifted)}")

    # C. spatial correlation by separation
    num2 = np.zeros(len(SEP) - 1); cnt2 = np.zeros(len(SEP) - 1); sq = []
    for a in range(len(keys)):
        for b in range(a + 1, len(keys)):
            (n1, p1), (n2, p2) = keys[a], keys[b]
            if n1 == n2 or p1 != p2 or const(n1) != const(n2) or not cells[keys[a]] or not cells[keys[b]]:
                continue
            k1, k2 = np.array(list(cells[keys[a]])), np.array(list(cells[keys[b]]))
            v1 = np.array([cells[keys[a]][tuple(k)][0] for k in k1]); v2 = np.array([cells[keys[b]][tuple(k)][0] for k in k2])
            d = np.linalg.norm((k1[:, None, :] - k2[None]) * CELL_M, axis=2)
            bins = np.digitize(d, SEP) - 1; ok = (bins >= 0) & (bins < len(SEP) - 1)
            np.add.at(num2, bins[ok], (v1[:, None] * v2[None])[ok]); np.add.at(cnt2, bins[ok], 1)
            sq += [v1 ** 2, v2 ** 2]
    v = np.mean(np.concatenate(sq))
    print("\nSpatial correlation of cell means, same pair, different flights, by separation (m):")
    print("  " + "  ".join(f"{SEP[i]:.2f}-{SEP[i + 1]:.2f} {num2[i] / cnt2[i] / v:+.2f}" for i in range(len(SEP) - 1)))

    # D. manual flights against the automatic map
    pooled = {}
    for n, vv in auto.items():
        for pair, t, s, r, p, *_ in vv:
            k = np.floor(p / CELL_M).astype(int)
            for key, val in zip(map(tuple, k), r):
                pooled.setdefault((const(n), pair, key), []).append(val)
    amap = {k: np.mean(v) for k, v in pooled.items() if len(v) >= 5}
    yaw0 = {c: np.median(np.concatenate([x[5] for n, vv in auto.items() if const(n) == c for x in vv]))
            for c in ("const3", "const4")}
    print(f"\nManual flights against the automatic flights' map ({len(amap)} mapped cells, >= 5 samples each); "
          f"automatic yaw: " + ", ".join(f"{c} {y:+.1f} deg" for c, y in yaw0.items()))
    for label, idx, bins in (("|yaw|", 5, YAW_BINS), ("tilt", 6, TILT_BINS)):
        print(f"  by {label} (deg): manual cell means (>= 3 samples) against the map; residual variance left "
              f"(share of the manual samples' variance)")
        for lo, hi in zip(bins[:-1], bins[1:]):
            pts, left, tot = [], [], []
            for n, vv in manual.items():
                for pair, t, s, r, p, yaw, tilt in vv:
                    a = np.abs(yaw - yaw0[const(n)]) if idx == 5 else tilt
                    m = (a >= lo) & (a < hi)
                    if not m.any():
                        continue
                    k = np.floor(p[m] / CELL_M).astype(int)
                    mv = np.array([amap.get((const(n), pair, tuple(x)), np.nan) for x in k])
                    has = np.isfinite(mv)
                    left.append(r[m][has] - mv[has]); tot.append(r[m][has])
                    for key, (mean, _) in cell_means(p[m][has], r[m][has]).items():
                        pts.append((mean, amap[(const(n), pair, key)]))
            if len(pts) < 10:
                print(f"    {lo:>2}-{hi:<2}  too few cells ({len(pts)})")
                continue
            pts = np.array(pts); left = np.concatenate(left); tot = np.concatenate(tot)
            print(f"    {lo:>2}-{hi:<2}  samples {len(tot):>6}  cells {len(pts):>4}  corr {np.corrcoef(pts[:, 0], pts[:, 1])[0, 1]:+.2f}"
                  f"  left {np.var(left) / np.var(tot):.2f}")


    # E. controls
    def build(exclude=None):
        pooled = {}
        for n, vv in auto.items():
            if n == exclude:
                continue
            for pair, t, s, r, p, *_ in vv:
                for key, val in zip(map(tuple, np.floor(p / CELL_M).astype(int)), r):
                    pooled.setdefault((const(n), pair, key), []).append(val)
        return {k: np.mean(v) for k, v in pooled.items() if len(v) >= 5}

    def against(n, vv, amap):
        pts, left, tot = [], [], []
        for pair, t, s, r, p, *_ in vv:
            k = np.floor(p / CELL_M).astype(int)
            mv = np.array([amap.get((const(n), pair, tuple(x)), np.nan) for x in k])
            has = np.isfinite(mv)
            left.append(r[has] - mv[has]); tot.append(r[has])
            for key, (mean, _) in cell_means(p[has], r[has]).items():
                pts.append((mean, amap[(const(n), pair, key)]))
        pts, left, tot = np.array(pts), np.concatenate(left), np.concatenate(tot)
        return (f"cells {len(pts):>4}  corr {np.corrcoef(pts[:, 0], pts[:, 1])[0, 1]:+.2f}"
                f"  variance removed {100 * (1 - np.var(left) / np.var(tot)):+4.0f} %")

    print("\nControls: each automatic flight (constellations 3, 4) against the others' map; each manual flight "
          "against the automatic map")
    for n, vv in auto.items():
        if const(n) in ("const3", "const4"):
            print(f"  {n:<28} {against(n, vv, build(n))}")
    for n, vv in manual.items():
        print(f"  {n:<28} {against(n, vv, amap)}")
    print("Manual flights against each other, shared cells (>= 3 samples each) by the two flights' yaw difference there:")
    for lo, hi in ((0, 5), (5, 15), (15, 30), (30, 180)):
        pts = []
        for i, a in enumerate(MANUAL):
            for b in MANUAL[i + 1:]:
                if const(a) != const(b):
                    continue
                for xa in manual[a]:
                    for xb in manual[b]:
                        if xa[0] != xb[0]:
                            continue
                        da, db = {}, {}
                        for d, x in ((da, xa), (db, xb)):
                            for key, r, y in zip(map(tuple, np.floor(x[4] / CELL_M).astype(int)), x[3], x[5]):
                                d.setdefault(key, []).append((r, y))
                        for key in da:
                            if key in db and len(da[key]) >= 3 and len(db[key]) >= 3:
                                A, B = np.array(da[key]), np.array(db[key])
                                if lo <= abs(A[:, 1].mean() - B[:, 1].mean()) < hi:
                                    pts.append((A[:, 0].mean(), B[:, 0].mean()))
        pts = np.array(pts)
        print(f"  {lo:>3}-{hi:<3} deg  cells {len(pts):>4}  corr {np.corrcoef(pts[:, 0], pts[:, 1])[0, 1]:+.2f}"
              if len(pts) > 10 else f"  {lo:>3}-{hi:<3} deg  too few cells")


if __name__ == "__main__":
    main()
