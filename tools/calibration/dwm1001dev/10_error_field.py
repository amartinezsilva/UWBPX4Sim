#!/usr/bin/env python3
"""Step 10: is the slowly varying error while moving a field in space?

The same diagnostic as lps_twr's 04_error_field.py and lps_tdoa's
08_error_field.py, on Cases II and IV (no replay). Residual: moving.py's
(range - distance - k_P (L - L_P), at each run's best time lag), minus each
(run, pair)'s median, winsorised at 3 robust sd. Reported:

- the share of the residual's variance that is slow: 1 - white / total, with
  the white part from the short-term noise (consecutive differences / sqrt 2),
  for all ranges and for moving ones only;
- the correlation of two residuals of one pair in one run, binned jointly by
  their time lag and the distance travelled between them (both nodes' paths
  added): a drift decays with time at fixed travel, a field with travel at
  fixed time;
- Case II only (static responders, a carried platform): repeatability of
  0.15 m cell means of the moving node's position between runs with the same
  responder placement, same pair against different pairs and a cell 1 m off,
  and their correlation by cell separation. Runs whose responders moved more
  than 5 cm are not compared.

The platform's orientation changes as it's carried, so a field fixed in space
and the antennas' pattern can't be fully told apart here.

Runs inside the container (ROS 2 for the poses, numpy).

Usage: python3 10_error_field.py [dataset dir, default ~/datasets/tiers_uwb]
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import bags
import moving

CASE2_BODY = {1: "platform_01", 2: "platform_02", 3: "platform_03", 4: "platform_04", 5: "uwb_01", 6: "uwb_02"}
CASE4_BODY = {k: f"turtlebot{k}" for k in range(1, 9)}
MOVING_NODES = (5, 6)          # Case II: the carried initiators
CELL = 0.15
MOVING_MPS = 0.1


def _track(poses, name):
    ps = np.array(poses[name])
    return ps[:, 0], ps[:, 1:4]


def load(root: Path, case: int):
    """Per (run, pair): dict with t, r (cm, winsorised), travel (m), speed, positions of both nodes."""
    body = CASE2_BODY if case == 2 else CASE4_BODY
    pattern = "*/ros2/*/*.db3" if case == 2 else "ros2/*/*.db3"
    out = []
    for db in sorted((root / f"case_{case}").glob(pattern)):
        ranges, poses = bags.read(db)
        lag, _, _ = moving.best_lag(ranges, poses, body)
        res = moving.residuals(ranges, poses, body, lag)
        setup = ("inside" if "inside" in str(db) else "outside") if case == 2 else "case4"
        for (i, j), (t, e, d, v) in res.items():
            if case == 2 and (i in MOVING_NODES) == (j in MOVING_NODES):
                continue                       # both on the platform (5-6): fixed distance
            pi = moving._position(_track(poses, body[i]), t + lag)
            pj = moving._position(_track(poses, body[j]), t + lag)
            step = np.r_[0, np.linalg.norm(np.diff(pi, axis=0), axis=1) + np.linalg.norm(np.diff(pj, axis=0), axis=1)]
            e = e - np.median(e)
            sd = moving.robust_sd(e)
            out.append({"run": db.parent.name, "setup": setup, "pair": (i, j), "t": t,
                        "r": np.clip(e, -3 * sd, 3 * sd), "travel": np.cumsum(step), "speed": v,
                        "pos_i": pi, "pos_j": pj})
    return out


def share(series, label):
    r = np.concatenate([s["r"] for s in series])
    diffs = np.concatenate([np.diff(s["r"]) for s in series])
    v = np.concatenate([s["speed"] for s in series])
    white = moving.robust_sd(diffs) / np.sqrt(2)
    total = moving.robust_sd(r)
    mv = v >= MOVING_MPS
    total_m = moving.robust_sd(r[mv])
    dm = np.concatenate([np.diff(s["r"])[(s["speed"][1:] >= MOVING_MPS) & (s["speed"][:-1] >= MOVING_MPS)] for s in series])
    white_m = moving.robust_sd(dm) / np.sqrt(2)
    print(f"\n{label}: {len(series)} pair series, {len(r)} ranges ({100 * mv.mean():.0f} % moving)")
    print(f"  all:    robust sd {total:.2f} cm, short-term {white:.2f} cm -> slow share {1 - white**2 / total**2:.2f}")
    print(f"  moving: robust sd {total_m:.2f} cm, short-term {white_m:.2f} cm -> slow share {1 - white_m**2 / total_m**2:.2f}")


def time_vs_travel(series, label):
    var = np.mean(np.concatenate([s["r"] for s in series]) ** 2)
    DT = [0, 0.15, 0.3, 0.6, 1.0, 2.0, 4.0]
    DS = [0, 0.05, 0.1, 0.2, 0.4, 0.8, 1.6, 3.2]
    num = np.zeros((len(DT) - 1, len(DS) - 1)); cnt = np.zeros_like(num)
    for s in series:
        t, tr, r = s["t"], s["travel"], s["r"]
        for k in range(1, 400):
            if k >= len(t):
                break
            dt, ds, prod = t[k:] - t[:-k], tr[k:] - tr[:-k], r[k:] * r[:-k]
            m = dt < DT[-1]
            if not m.any():
                break
            i = np.digitize(dt[m], DT) - 1; j = np.digitize(ds[m], DS) - 1
            good = (j >= 0) & (j < len(DS) - 1)
            np.add.at(num, (i[good], j[good]), prod[m][good]); np.add.at(cnt, (i[good], j[good]), 1)
    print(f"\n{label}: correlation of residual pairs by time lag (rows, s) and travel between them (columns, m); n < 1000 shown as '.'")
    print("  dt \\ ds     " + " ".join(f"{DS[j]:>4.2f}-{DS[j+1]:<4.2f}" for j in range(len(DS) - 1)))
    for i in range(len(DT) - 1):
        cells = [f"{num[i, j] / cnt[i, j] / var:>+9.2f}" if cnt[i, j] >= 1000 else f"{'.':>9}" for j in range(len(DS) - 1)]
        print(f"  {DT[i]:>4.2f}-{DT[i+1]:<4.2f}  " + " ".join(cells))


def cell_means(p, r):
    k = np.floor(p / CELL).astype(int)
    out = {}
    for key in {tuple(x) for x in k}:
        sel = np.all(k == key, axis=1)
        if sel.sum() >= 3:
            out[key] = r[sel].mean()
    return out


def repeatability(series):
    """Case II: cell maps over the moving node's position, per (run, pair)."""
    maps = {}
    for s in series:
        i, j = s["pair"]
        moving_pos, fixed_pos = (s["pos_j"], s["pos_i"]) if j in MOVING_NODES else (s["pos_i"], s["pos_j"])
        maps[(s["setup"], s["run"], s["pair"])] = (cell_means(moving_pos, s["r"]), np.median(fixed_pos, axis=0))
    keys = list(maps)
    q = lambda v: (f"n {len(v):>3}  median {np.median(v):+.2f}  [{np.percentile(v, 10):+.2f}, {np.percentile(v, 90):+.2f}] (10-90 %)"
                   if v else "n   0")
    same, other, shifted, moved = [], [], [], 0
    SEP = [0, 0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 3.0]
    num = np.zeros(len(SEP) - 1); cnt = np.zeros(len(SEP) - 1); sq = []
    off = int(round(1.0 / CELL))
    for x in range(len(keys)):
        for y in range(x + 1, len(keys)):
            (s1, r1, p1), (s2, r2, p2) = keys[x], keys[y]
            if s1 != s2 or r1 == r2:
                continue
            (c1, f1), (c2, f2) = maps[keys[x]], maps[keys[y]]
            if p1 == p2 and np.linalg.norm(f1 - f2) > 0.05:
                moved += 1
                continue
            shared = [k for k in c1 if k in c2]
            if len(shared) < 10:
                continue
            v = np.array([(c1[k], c2[k]) for k in shared])
            rho = np.corrcoef(v[:, 0], v[:, 1])[0, 1]
            if p1 != p2:
                other.append(rho)
                continue
            same.append(rho)
            sh = [(k, (k[0] + off, k[1], k[2])) for k in c1 if (k[0] + off, k[1], k[2]) in c2]
            if len(sh) >= 10:
                w = np.array([(c1[k], c2[k2]) for k, k2 in sh]); shifted.append(np.corrcoef(w[:, 0], w[:, 1])[0, 1])
            k1 = np.array(list(c1)); k2 = np.array(list(c2))
            v1 = np.array([c1[tuple(k)] for k in k1]); v2 = np.array([c2[tuple(k)] for k in k2])
            d = np.linalg.norm((k1[:, None, :] - k2[None]) * CELL, axis=2)
            b = np.digitize(d, SEP) - 1; ok = (b >= 0) & (b < len(SEP) - 1)
            np.add.at(num, b[ok], (v1[:, None] * v2[None])[ok]); np.add.at(cnt, b[ok], 1)
            sq += [v1 ** 2, v2 ** 2]
    print(f"\nCase II: repeatability of {CELL} m cell means (moving node's position) between runs, same responder placement"
          f" ({moved} same-pair run pairs skipped: responder moved > 5 cm)")
    print(f"  same pair:               {q(same)}")
    print(f"  different pairs:         {q(other)}")
    print(f"  same pair, cell 1 m off: {q(shifted)}")
    if sq:
        var = np.mean(np.concatenate(sq))
        print("  spatial correlation, same pair, different runs, by separation (m):")
        print("  " + "  ".join(f"{SEP[i]:.2f}-{SEP[i+1]:.2f} {num[i] / cnt[i] / var:+.2f}" if cnt[i] else f"{SEP[i]:.2f}-{SEP[i+1]:.2f} -"
                             for i in range(len(SEP) - 1)))


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else bags.DEFAULT_DIR
    case2 = load(root, 2)
    case4 = load(root, 4)
    share(case2, "Case II")
    share(case4, "Case IV")
    time_vs_travel(case2, "Case II")
    time_vs_travel(case4, "Case IV")
    repeatability(case2)


if __name__ == "__main__":
    main()
