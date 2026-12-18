"""Ranging while moving: residuals, time lag, noise, outliers and missed rounds.

Shared by Case II (05_case2_moving.py) and Case IV (06_case4_moving.py). The
residual of a range is range - distance - k_P (L - L_P), with k_P = 1.0 cm/dB
(Cases I and III) and L = 20 log10(d), and then minus its pair's median (the
pair's offset). Positions are OptiTrack's, interpolated at the range's time
plus a lag; a pair's speed is the faster of its two nodes.
"""

from __future__ import annotations

from collections import defaultdict

import numpy as np

K_P, L_P = 1.0, 6.0
LAGS = np.arange(-0.5, 0.501, 0.01)
OUTLIER_CM = 30.0
SPEED_BINS = [0.0, 0.1, 0.3, 0.5, 0.8, 1.2, 5.0]
DIST_BINS = [0, 2, 4, 6, 8, 10, 12]


def robust_sd(x) -> float:
    x = np.asarray(x, float)
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def _position(track, t):
    ts, xyz = track
    return np.stack([np.interp(t, ts, xyz[:, c]) for c in range(3)], axis=1)


def _speed(track, t):
    return np.linalg.norm(_position(track, t + 0.05) - _position(track, t - 0.05), axis=1) / 0.1


def residuals(ranges, poses, body, lag):
    """{pair: (t, residual cm before removing the pair median, distance m, speed m/s)},
    for the pairs whose two nodes both have a body (body: node -> rigid-body name)."""
    tracks = {}
    for node, name in body.items():
        if name in poses:
            ps = np.array(poses[name])
            tracks[node] = (ps[:, 0], ps[:, 1:4])
    out = {}
    for (i, j), rs in ranges.items():
        if i not in tracks or j not in tracks:
            continue
        rs = np.array(rs)
        t, r = rs[:, 0], rs[:, 1]
        d = np.linalg.norm(_position(tracks[i], t + lag) - _position(tracks[j], t + lag), axis=1)
        e = 100 * (r - d) - K_P * (20 * np.log10(d) - L_P)
        v = np.maximum(_speed(tracks[i], t + lag), _speed(tracks[j], t + lag))
        out[(i, j)] = (t, e, d, v)
    return out


def centred(res):
    return np.concatenate([e - np.median(e) for _, e, _, _ in res.values()])


def best_lag(ranges, poses, body):
    """(lag s, robust sd at that lag, robust sd at lag 0)"""
    sds = [robust_sd(centred(residuals(ranges, poses, body, lag))) for lag in LAGS]
    best = int(np.argmin(sds))
    return LAGS[best], sds[best], sds[len(LAGS) // 2]


class Summary:
    """Pools runs per group (e.g. responder placement) and prints the tables."""

    def __init__(self):
        self.pooled = defaultdict(list)       # group -> [(residual, speed)]
        self.short_term = defaultdict(list)   # group -> [consecutive differences]
        self.gaps = defaultdict(lambda: [0, 0])   # distance bin -> [missed, expected]

    def add(self, group, res):
        for t, e, d, v in res.values():
            self.pooled[group] += list(zip(e - np.median(e), v))
            self.short_term[group].append(np.diff(e))
            period = np.median(np.diff(t))
            missed = np.maximum(np.round(np.diff(t) / period) - 1, 0)
            for b, m in zip(np.digitize(d[1:], DIST_BINS) - 1, missed):
                self.gaps[b][0] += m
                self.gaps[b][1] += m + 1

    def print(self, label):
        for group, rows in sorted(self.pooled.items()):
            e = np.array([r[0] for r in rows]); v = np.array([r[1] for r in rows])
            # Short-term noise: consecutive differences within each pair (error that
            # changes slowly with position cancels; random noise doesn't), / sqrt 2.
            diffs = np.concatenate(self.short_term[group])
            print(f"\n{group} {label}: short-term noise {robust_sd(diffs) / np.sqrt(2):.2f} cm "
                  f"(robust sd of consecutive differences / sqrt 2)")
            print("  residual by speed")
            print(f"  {'speed (m/s)':<12} {'ranges':>7} {'robust sd':>9} {'sd <30cm':>9} {'>30 cm':>7} {'>+30':>6} {'<-30':>6}")
            for lo, hi in zip(SPEED_BINS, SPEED_BINS[1:]):
                m = (v >= lo) & (v < hi)
                if m.sum() < 50:
                    continue
                x = e[m]
                inl = x[np.abs(x) <= OUTLIER_CM]
                print(f"  {lo:.1f}-{hi:<8.1f} {m.sum():>7} {robust_sd(x):>9.2f} {inl.std(ddof=1):>9.2f} "
                      f"{100 * np.mean(np.abs(x) > OUTLIER_CM):>6.2f}% {100 * np.mean(x > OUTLIER_CM):>5.2f}% "
                      f"{100 * np.mean(x < -OUTLIER_CM):>5.2f}%")

        print("\nMissed rounds by distance (all runs)")
        for b, (lo, hi) in enumerate(zip(DIST_BINS, DIST_BINS[1:])):
            missed, expected = self.gaps[b]
            if expected:
                print(f"  {lo:>2}-{hi:<3} m  {int(expected):>7} rounds  {100 * missed / expected:5.2f}% missed")
