#!/usr/bin/env python3
"""Step 1: data check of MILUV's UWB ranges, before any replay.

Per experiment:
- rates: ranges per second per tag-anchor and tag-tag pair;
- ground truth: gt_range recomputed from Vicon and the tag moment arms
  (dataset.py), against the file's column, to confirm the conventions;
- lag: the Vicon time shift (-300 to +300 ms) that minimises the robust sd of
  the raw error on moving tag-anchor links (speed above 0.3 m/s);
- raw error e = range_raw - gt_range: median, robust sd (1.4826 MAD), short-
  term noise (consecutive ranges of a pair less than 0.2 s apart, difference
  / sqrt 2), tails beyond 30 cm from the pair's median, gross errors (1 m or
  more), still and moving parts (tag speed below / above 0.1 m/s);
- received-power slope within pair: e against L = 20 log10(d), each pair's
  mean removed, samples within 30 cm of the pair's median.

Pooled: one offset per radio (anchors and tags) from the pairs' median raw
errors, e_ij = b_i + b_j, least squares (the pair offset is the sum of two
radios' offsets, as in dwm1001dev Case III), and the remaining spread.

Usage: python3 01_check.py [miluv_root]   (default ~/datasets/miluv)
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import dataset

ROBUST = 1.4826


def rsd(x):
    x = np.asarray(x, float)
    return ROBUST * np.median(np.abs(x - np.median(x))) if len(x) else float("nan")


def positions(exp, nodes, t):
    """True positions (n, 3) of the nodes at times t, one lookup per node."""
    out = np.empty((len(t), 3))
    for n in np.unique(nodes):
        k = nodes == n
        out[k] = exp.position_of(n, t[k])
    return out


def true_range(exp, fr, to, t):
    return np.linalg.norm(positions(exp, fr, t) - positions(exp, to, t), axis=-1)


def speeds(exp, nodes, t, dt=0.05):
    return np.linalg.norm(positions(exp, nodes, t + dt) - positions(exp, nodes, t - dt), axis=-1) / (2 * dt)


FLYING_Z_M = 0.3


def stats(t, fr, to, e, e_pair, gt, mask, exp):
    """Noise, short-term noise, tails, gross errors and power slope of one group."""
    if mask.sum() < 50:
        return None
    st, se, sl = [], [], []
    keys = np.minimum(fr, to) * 100 + np.maximum(fr, to)
    for k in np.unique(keys[mask]):
        idx = np.flatnonzero(mask & (keys == k))
        close = np.diff(t[idx]) < 0.2
        st += list(np.diff(e[idx])[close] / np.sqrt(2))
        keep = idx[np.abs(e_pair[idx]) < 0.3]
        if len(keep) > 30:
            L = 20 * np.log10(gt[keep])
            se += list(e[keep] - e[keep].mean())
            sl += list(L - L.mean())
    return {
        "n": int(mask.sum()),
        "rsd": rsd(e_pair[mask]) * 100,
        "short": rsd(st) * 100 if len(st) > 30 else float("nan"),
        "n_short": len(st),
        "tail": np.mean(np.abs(e_pair[mask]) > 0.3) * 100,
        "gross": np.mean(np.abs(e_pair[mask]) >= 1.0) * 100,
        "kp": np.polyfit(sl, se, 1)[0] * 100 if len(sl) > 100 else float("nan"),
        "L_span": (np.percentile(20 * np.log10(gt[mask]), 95) - np.percentile(20 * np.log10(gt[mask]), 5)),
    }


def check(exp):
    t = dataset.column(exp, "timestamp")
    fr, to = dataset.column(exp, "from_id"), dataset.column(exp, "to_id")
    raw, gt = dataset.column(exp, "range_raw"), dataset.column(exp, "gt_range")
    out = {"name": exp.name, "n": len(t), "dur": t[-1] - t[0]}

    # ground truth recomputed
    my_gt = true_range(exp, fr, to, t)
    out["gt_diff_med"] = np.median(np.abs(my_gt - gt)) * 100
    out["gt_diff_p99"] = np.percentile(np.abs(my_gt - gt), 99) * 100

    is_anchor = np.isin(to, list(exp.anchors)) | np.isin(fr, list(exp.anchors))
    pairs = {}
    for i in range(len(t)):
        pairs.setdefault((min(fr[i], to[i]), max(fr[i], to[i])), []).append(i)
    ta = [p for p in pairs if p[0] in exp.anchors]
    tt = [p for p in pairs if p[0] not in exp.anchors]
    out["rate_ta"] = np.median([len(pairs[p]) for p in ta]) / out["dur"] if ta else float("nan")
    out["rate_tt"] = np.median([len(pairs[p]) for p in tt]) / out["dur"] if tt else float("nan")
    out["n_ta"], out["n_tt"] = len(ta), len(tt)

    tag = np.where(np.isin(fr, list(exp.anchors)), to, fr)
    spd = speeds(exp, tag, t)
    out["moving_share"] = np.mean(spd > 0.1) * 100

    # lag scan on moving tag-anchor links
    sel = is_anchor & (spd > 0.3)
    lags = np.arange(-0.3, 0.301, 0.01)
    if sel.sum() > 200:
        keys = np.minimum(fr[sel], to[sel]) * 100 + np.maximum(fr[sel], to[sel])
        score = []
        for lag in lags:
            e = raw[sel] - true_range(exp, fr[sel], to[sel], t[sel] - lag)
            for k in np.unique(keys):
                e[keys == k] -= np.median(e[keys == k])
            score.append(rsd(e))
        out["lag_ms"] = lags[int(np.argmin(score))] * 1000
        out["lag_gain_cm"] = (score[len(lags) // 2] - min(score)) * 100
    else:
        out["lag_ms"] = out["lag_gain_cm"] = float("nan")

    e = raw - gt
    out["bad"] = int(np.sum(~np.isfinite(e)))
    e_pair = np.full(len(t), np.nan)
    for p, idx in pairs.items():
        e_pair[idx] = e[idx] - np.median(e[idx])
    # flying: every tag of the link above FLYING_Z_M (anchors count as flying)
    z_min = np.minimum(np.where(np.isin(fr, list(exp.anchors)), 9.0, positions(exp, fr, t)[:, 2]),
                       np.where(np.isin(to, list(exp.anchors)), 9.0, positions(exp, to, t)[:, 2]))
    flying = z_min > FLYING_Z_M
    out["median_cm"] = np.median(e[is_anchor & flying]) * 100 if np.any(is_anchor & flying) else float("nan")
    out["groups"] = {
        "TA flying": is_anchor & flying,
        "TA flying, hover": is_anchor & flying & (spd < 0.1),
        "TA flying, >0.5 m/s": is_anchor & flying & (spd > 0.5),
        "TA ground": is_anchor & ~flying,
        "TT flying": ~is_anchor & flying,
    }
    out["stats"] = {g: stats(t, fr, to, e, e_pair, gt, m, exp) for g, m in out["groups"].items()}

    # body shadow: angle at the tag between the anchor and its own drone's centre
    sel = is_anchor
    anchor = np.where(np.isin(fr, list(exp.anchors)), fr, to)
    p_tag = positions(exp, tag[sel], t[sel])
    p_anc = positions(exp, anchor[sel], t[sel])
    p_ctr = np.empty_like(p_tag)
    for g in np.unique(tag[sel]):
        k = tag[sel] == g
        p_ctr[k] = exp.pose_at(exp.robot_of(g), t[sel][k])[0]
    u = p_anc - p_tag
    v = p_ctr - p_tag
    cos = np.sum(u * v, axis=1) / np.linalg.norm(u, axis=1) / np.linalg.norm(v, axis=1)
    static_exp = exp.info["trajectory"] == "Static"
    phase = np.where(flying[sel], "static" if static_exp else "flying", "ground")
    out["shadow"] = (cos, e_pair[sel], e[sel], phase)
    out["e"], out["fr"], out["to"], out["pairs"] = e, fr, to, pairs
    return out


def radio_offsets(results):
    """Least-squares radio offsets from all pairs' median raw errors."""
    rows, vals, weights = [], [], []
    radios = sorted({int(n) for r in results for p in r["pairs"] for n in p})
    col = {n: k for k, n in enumerate(radios)}
    for r in results:
        for p, idx in r["pairs"].items():
            if len(idx) < 30:
                continue
            row = np.zeros(len(radios))
            row[col[int(p[0])]] += 1
            row[col[int(p[1])]] += 1
            rows.append(row)
            vals.append(np.median(r["e"][idx]))
    A, y = np.array(rows), np.array(vals)
    b, *_ = np.linalg.lstsq(A, y, rcond=None)
    resid = y - A @ b
    return dict(zip(radios, b)), resid


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_DIR
    names = [r["experiment"] for r in dataset.experiments(root)]
    print(f"{len(names)} experiments under {root}/data\n")
    results = []
    for name in names:
        r = check(dataset.load(name, root))
        results.append(r)
        print(f"{name}: {r['dur']:.0f} s, {r['n_ta']} tag-anchor / {r['n_tt']} tag-tag pairs at "
              f"{r['rate_ta']:.1f} / {r['rate_tt']:.1f} Hz each; gt recomputed within {r['gt_diff_p99']:.2f} cm (p99); "
              f"lag {r['lag_ms']:+.0f} ms (gains {r['lag_gain_cm']:.2f} cm); moving {r['moving_share']:.0f} %; "
              f"TA flying median {r['median_cm']:+.1f} cm" + (f"; {r['bad']} non-finite" if r["bad"] else ""))
        for g, st in r["stats"].items():
            if st:
                print(f"    {g:<20} n {st['n']:>6}  rsd {st['rsd']:5.2f}  short {st['short']:5.2f} (n {st['n_short']})  "
                      f"tail>30cm {st['tail']:5.2f} %  gross {st['gross']:.3f} %  kP {st['kp']:+.2f} cm/dB "
                      f"(L span {st['L_span']:.1f} dB)", flush=True)

    print("\nBody shadow, tag-anchor links: cos of the angle at the tag between the anchor and its"
          " own drone's centre (+1: the drone's centre on the line to the anchor)")
    cos = np.concatenate([r["shadow"][0] for r in results])
    ep = np.concatenate([r["shadow"][1] for r in results])
    er = np.concatenate([r["shadow"][2] for r in results])
    ph = np.concatenate([r["shadow"][3] for r in results])
    for phase in ("flying", "ground", "static"):
      print(f" {phase} ({'static experiments, tag above 0.3 m' if phase == 'static' else phase}):")
      for lo, hi in ((-1, -0.5), (-0.5, 0), (0, 0.5), (0.5, 0.8), (0.8, 1.01)):
        k = (cos >= lo) & (cos < hi) & (ph == phase)
        if k.sum() > 50:
            print(f"  cos {lo:+.1f} to {hi:+.1f}: n {k.sum():>6}  raw median {np.median(er[k]) * 100:+6.1f} cm  "
                  f"(pair median removed: {np.median(ep[k]) * 100:+6.1f})  rsd {rsd(ep[k]) * 100:5.2f}  "
                  f"tail>30cm {np.mean(np.abs(ep[k]) > 0.3) * 100:5.1f} %")

    offs, resid = radio_offsets(results)
    print("\nRadio offsets (cm), least squares over every pair's median raw error, all experiments:")
    print("  " + ", ".join(f"{n}: {v * 100:+.1f}" for n, v in offs.items()))
    anchors = [v for n, v in offs.items() if n < 10]
    tags = [v for n, v in offs.items() if n >= 10]
    print(f"  anchors: mean {np.mean(anchors) * 100:+.1f}, sd {np.std(anchors) * 100:.1f}; "
          f"tags: mean {np.mean(tags) * 100:+.1f}, sd {np.std(tags) * 100:.1f}")
    print(f"  pair medians left after the offsets: robust sd {rsd(resid) * 100:.1f} cm, sd {np.std(resid) * 100:.1f} cm "
          f"({len(resid)} pair-experiments)")


if __name__ == "__main__":
    main()
