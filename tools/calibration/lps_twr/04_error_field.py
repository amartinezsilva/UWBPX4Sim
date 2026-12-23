#!/usr/bin/env python3
"""Step 4: is the slowly varying error in flight a drift in time, or a field in space?

A diagnostic on the real flights only (no replay). Residual: each range minus
the true distance, minus each (flight, anchor)'s median, flying only,
winsorised at 3 robust sd. Reported:

- the correlation of two residuals of one anchor in one flight, binned jointly
  by their time lag and the distance the tag travelled between them: a drift
  decays with time at fixed distance, a field with distance at fixed time;
- repeatability of 0.15 m cell means between flights: same trajectory and
  different trajectories (different velocity and tilt in a cell), same anchor
  against different anchors, and against a cell 1 m away;
- the spatial correlation of cell means between different flights, same
  anchor, by cell separation.

Yaw is held constant in these flights, so a field fixed in space and one
fixed in the body frame (the tag antenna's pattern) can't be told apart here.

Usage: python3 04_error_field.py [path/to/uwb_dataset.zip]   (in the container)
"""
import sys
from pathlib import Path

import numpy as np

import dataset


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    flights, anchors = dataset.load(zip_path)
    series = []          # (flight, anchor, t, s, r, pos)
    for f in flights:
        # cumulative path length along the track
        seg = np.linalg.norm(np.diff(f.track[:, 1:], axis=0), axis=1)
        cum = np.r_[0, np.cumsum(seg)]
        for a, rows in f.ranges.items():
            t = rows[:, 0]
            ok = (t >= f.track[0, 0]) & (t <= f.track[-1, 0]) & f.flying(t)
            t, rng = t[ok], rows[ok, 1]
            p = f.tag_at(t)
            e = 100 * (rng - np.linalg.norm(p - np.array(anchors[a]), axis=1))
            e -= np.median(e)
            sd = 1.4826 * np.median(np.abs(e))
            r = np.clip(e, -3 * sd, 3 * sd)
            series.append((f.name, f.trajectory, a, t, np.interp(t, f.track[:, 0], cum), r, p))

    var = np.mean(np.concatenate([x[5] for x in series]) ** 2)
    DT = [0, 0.15, 0.3, 0.6, 1.0, 2.0, 4.0]
    DS = [0, 0.05, 0.1, 0.2, 0.4, 0.8, 1.6, 3.2]
    num = np.zeros((len(DT) - 1, len(DS) - 1)); cnt = np.zeros_like(num)
    for _, _, _, t, s, r, _ in series:
        for k in range(1, 200):
            if k >= len(t):
                break
            dt, ds, prod = t[k:] - t[:-k], s[k:] - s[:-k], r[k:] * r[:-k]
            m = dt < DT[-1]
            if not m.any():
                break
            i = np.digitize(dt[m], DT) - 1; j = np.digitize(ds[m], DS) - 1
            good = (j >= 0) & (j < len(DS) - 1)
            np.add.at(num, (i[good], j[good]), prod[m][good]); np.add.at(cnt, (i[good], j[good]), 1)
    print(f"Correlation of residual pairs by time lag (rows, s) and distance travelled between them (columns, m); n < 2000 shown as '.'")
    print("  dt \\ ds     " + " ".join(f"{DS[j]:>4.2f}-{DS[j+1]:<4.2f}" for j in range(len(DS) - 1)))
    for i in range(len(DT) - 1):
        cells = [f"{num[i, j] / cnt[i, j] / var:>+9.2f}" if cnt[i, j] >= 2000 else f"{'.':>9}" for j in range(len(DS) - 1)]
        print(f"  {DT[i]:>4.2f}-{DT[i+1]:<4.2f}  " + " ".join(cells))

    # Repeatability across flights of the same trajectory, same anchor, same 0.15 m cell
    CELL = 0.15
    def cells(p, r):
        k = np.floor(p / CELL).astype(int); out = {}
        for key in {tuple(x) for x in k}:
            sel = np.all(k == key, axis=1)
            if sel.sum() >= 3:
                out[key] = r[sel].mean()
        return out
    same, other, shifted = [], [], []
    by = {}
    for name, traj, a, t, s, r, p in series:
        by[(name, traj, a)] = cells(p, r)
    keys = list(by)
    for x in range(len(keys)):
        for y in range(x + 1, len(keys)):
            (n1, t1, a1), (n2, t2, a2) = keys[x], keys[y]
            if t1 != t2 or n1 == n2:
                continue
            c1, c2 = by[keys[x]], by[keys[y]]
            shared = [k for k in c1 if k in c2]
            if len(shared) < 10:
                continue
            v = np.array([(c1[k], c2[k]) for k in shared])
            rho = np.corrcoef(v[:, 0], v[:, 1])[0, 1]
            (same if a1 == a2 else other).append(rho)
            if a1 == a2:   # control: compare with a cell 1 m away in x
                sh = [(k, (k[0] + int(round(1.0 / CELL)), k[1], k[2])) for k in c1 if (k[0] + int(round(1.0 / CELL)), k[1], k[2]) in c2]
                if len(sh) >= 10:
                    w = np.array([(c1[k], c2[k2]) for k, k2 in sh]); shifted.append(np.corrcoef(w[:, 0], w[:, 1])[0, 1])
    q = lambda v: f"n {len(v):>3}  median {np.median(v):+.2f}  [{np.percentile(v, 10):+.2f}, {np.percentile(v, 90):+.2f}] (10-90 %)"
    print(f"\nRepeatability of {CELL} m cell means between two flights of the same trajectory:")
    print(f"  same anchor:              {q(same)}")
    print(f"  different anchors:        {q(other)}")
    print(f"  same anchor, cell 1 m off: {q(shifted)}")

    # Different trajectories through the same cells (different velocity and tilt there)
    cross, cross_other = [], []
    for x in range(len(keys)):
        for y in range(x + 1, len(keys)):
            (n1, t1, a1), (n2, t2, a2) = keys[x], keys[y]
            if t1 == t2:
                continue
            c1, c2 = by[keys[x]], by[keys[y]]
            shared = [k for k in c1 if k in c2]
            if len(shared) < 10:
                continue
            v = np.array([(c1[k], c2[k]) for k in shared])
            (cross if a1 == a2 else cross_other).append(np.corrcoef(v[:, 0], v[:, 1])[0, 1])
    print(f"\nDifferent trajectories, shared cells:")
    print(f"  same anchor:              {q(cross)}")
    print(f"  different anchors:        {q(cross_other)}")

    # Spatial correlation of cell means between different flights, same anchor, by cell separation
    SEP = [0, 0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0]
    num2 = np.zeros(len(SEP) - 1); cnt2 = np.zeros(len(SEP) - 1); sq = []
    for a in range(8):
        fl = [k for k in keys if k[2] == a]
        for x in range(len(fl)):
            for y in range(x + 1, len(fl)):
                c1, c2 = by[fl[x]], by[fl[y]]
                k1 = np.array(list(c1)); k2 = np.array(list(c2))
                v1 = np.array([c1[tuple(k)] for k in k1]); v2 = np.array([c2[tuple(k)] for k in k2])
                d = np.linalg.norm((k1[:, None, :] - k2[None]) * CELL, axis=2)
                b = np.digitize(d, SEP) - 1; ok = (b >= 0) & (b < len(SEP) - 1)
                np.add.at(num2, b[ok], (v1[:, None] * v2[None])[ok]); np.add.at(cnt2, b[ok], 1)
                sq += [v1 ** 2, v2 ** 2]
    v = np.mean(np.concatenate(sq))
    print("\nSpatial correlation of cell means, same anchor, different flights, by separation (m):")
    print("  " + "  ".join(f"{SEP[i]:.2f}-{SEP[i+1]:.2f} {num2[i] / cnt2[i] / v:+.2f}" for i in range(len(SEP) - 1)))


if __name__ == "__main__":
    main()
