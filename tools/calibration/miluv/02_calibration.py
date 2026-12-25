#!/usr/bin/env python3
"""Step 2: what MILUV's own calibration contains, from the CSVs alone.

The devkit (preprocess/process_uwb.py) turns range_raw into range with
per-radio antenna delays and a bias curve in received power, both fitted on
the authors' calibration flights; the curves sit in a pickle, which isn't
loaded here (unpickling runs code). Their correction is recovered per sample
as range - range_raw.

1. Decomposition: the correction fitted as one constant per radio plus a
   curve in first-path power (mean of fpp1 and fpp2, 2 dB bins), least
   squares over every link.
2. Their radio constants against the offsets fitted on the raw errors
   (01_check.py's least squares over pair medians), both mean-removed.
3. Received-power bias, on our definition: within each pair (pair means
   removed), the raw error against L = 20 log10(d) (the plugin's loss at
   n = 2) and against first-path power, separately and jointly; and how
   first-path power follows L, binned, to see whether it saturates at short
   range. Tag-anchor links with the drone behind the tag (cos below -0.5,
   01_check.py) and tag-tag links, flying, samples within 30 cm of the
   pair's median.
4. The drone's own side (01_check.py) in raw and calibrated ranges.

Usage: python3 02_calibration.py [miluv_root]   (default ~/datasets/miluv)
"""

from __future__ import annotations

import sys
from importlib import import_module
from pathlib import Path

import numpy as np

import dataset

chk = import_module("01_check")
rsd = chk.rsd
FPP_BINS = np.arange(-100.0, -73.0, 2.0)


def collect(root):
    """One row per range: experiment's arrays concatenated."""
    cols = {k: [] for k in ("corr", "fpp", "fr", "to", "e_raw", "e_cal", "L", "cos", "fly", "ta", "pair")}
    for r in dataset.experiments(root):
        exp = dataset.load(r["experiment"], root)
        c = lambda n: dataset.column(exp, n)
        t, fr, to = c("timestamp"), c("from_id"), c("to_id")
        raw, cal, gt = c("range_raw"), c("range"), c("gt_range")
        fpp = (c("fpp1") + c("fpp2")) / 2
        anchors = list(exp.anchors)
        ta = np.isin(fr, anchors) | np.isin(to, anchors)
        tag = np.where(np.isin(fr, anchors), to, fr)
        other = np.where(np.isin(fr, anchors), fr, to)
        p_tag = chk.positions(exp, tag, t)
        p_oth = chk.positions(exp, other, t)
        p_ctr = np.empty_like(p_tag)
        for g in np.unique(tag):
            k = tag == g
            p_ctr[k] = exp.pose_at(exp.robot_of(g), t[k])[0]
        u, v = p_oth - p_tag, p_ctr - p_tag
        cos = np.sum(u * v, 1) / np.linalg.norm(u, axis=1) / np.linalg.norm(v, axis=1)
        z_oth = np.where(ta, 9.0, p_oth[:, 2])
        fly = (p_tag[:, 2] > chk.FLYING_Z_M) & (z_oth > chk.FLYING_Z_M) & (r["trajectory"] != "Static")
        ok = np.isfinite(cal) & np.isfinite(fpp) & np.isfinite(raw)
        pair = np.array([f"{r['experiment']}/{int(min(a, b))}-{int(max(a, b))}" for a, b in zip(fr, to)])
        for k, val in (("corr", cal - raw), ("fpp", fpp), ("fr", fr), ("to", to), ("e_raw", raw - gt),
                       ("e_cal", cal - gt), ("L", 20 * np.log10(gt)), ("cos", cos), ("fly", fly), ("ta", ta),
                       ("pair", pair)):
            cols[k].append(val[ok])
    return {k: np.concatenate(v) for k, v in cols.items()}


def decompose(d):
    radios = sorted(set(d["fr"]) | set(d["to"]))
    col = {n: i for i, n in enumerate(radios)}
    n = len(d["corr"])
    A = np.zeros((n, len(radios)))
    A[np.arange(n), [col[x] for x in d["fr"]]] += 1
    A[np.arange(n), [col[x] for x in d["to"]]] += 1
    bi = np.clip(np.digitize(d["fpp"], FPP_BINS) - 1, 0, len(FPP_BINS) - 2)
    B = np.zeros((n, len(FPP_BINS) - 1))
    B[np.arange(n), bi] = 1
    X = np.hstack([A, B[:, 1:]])          # first power bin is the reference
    coef, *_ = np.linalg.lstsq(X, d["corr"], rcond=None)
    res = d["corr"] - X @ coef
    curve = np.concatenate([[0.0], coef[len(radios):]])
    return radios, coef[:len(radios)], curve, np.bincount(bi, minlength=len(FPP_BINS) - 1), res


def raw_offsets(d):
    """Radio offsets from the pairs' median raw errors (as 01_check.py)."""
    radios = sorted(set(d["fr"]) | set(d["to"]))
    col = {n: i for i, n in enumerate(radios)}
    rows, vals = [], []
    for p in np.unique(d["pair"]):
        k = d["pair"] == p
        if k.sum() < 30:
            continue
        row = np.zeros(len(radios))
        row[col[d["fr"][k][0]]] += 1
        row[col[d["to"][k][0]]] += 1
        rows.append(row)
        vals.append(np.median(d["e_raw"][k]))
    b, *_ = np.linalg.lstsq(np.array(rows), np.array(vals), rcond=None)
    return dict(zip(radios, b))


def within_pair(d, mask):
    """Pair-demeaned e, L, fpp of the selected samples within 30 cm of their pair's median."""
    e, L, f = [], [], []
    for p in np.unique(d["pair"][mask]):
        k = mask & (d["pair"] == p)
        if k.sum() < 30:
            continue
        ek = d["e_raw"][k]
        keep = np.abs(ek - np.median(ek)) < 0.3
        if keep.sum() < 30:
            continue
        for out, x in ((e, ek[keep]), (L, d["L"][k][keep]), (f, d["fpp"][k][keep])):
            out.append(x - x.mean())
    return np.concatenate(e), np.concatenate(L), np.concatenate(f)


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_DIR
    d = collect(root)
    print(f"{len(d['corr'])} ranges ({d['ta'].sum()} tag-anchor), {len(dataset.experiments(root))} experiments\n")

    print("1. The dataset's correction, range - range_raw:")
    print(f"   median {np.median(d['corr']) * 100:+.1f} cm, 5-95 % [{np.percentile(d['corr'], 5) * 100:+.1f}, "
          f"{np.percentile(d['corr'], 95) * 100:+.1f}], sd {np.std(d['corr']) * 100:.2f} cm")
    radios, const, curve, cnt, res = decompose(d)
    print(f"   one constant per radio + a curve in first-path power leave sd {np.std(res) * 100:.2f} cm "
          f"(robust {rsd(res) * 100:.2f})")
    print("   power curve (cm, relative to the lowest bin; only bins with 200 or more ranges):")
    for j in range(len(FPP_BINS) - 1):
        if cnt[j] >= 200:
            print(f"     {FPP_BINS[j]:.0f} to {FPP_BINS[j + 1]:.0f} dBm: {curve[j] * 100:+6.1f}  (n {cnt[j]})")

    print("\n2. Radio constants, mean removed (cm): the dataset's correction (sign flipped: the offset it removes)"
          " against the offsets fitted on the raw errors")
    raw_off = raw_offsets(d)
    theirs = -np.array(const)
    ours = np.array([raw_off[n] for n in radios])
    for group, sel in (("anchors", [n < 10 for n in radios]), ("tags", [n >= 10 for n in radios])):
        sel = np.array(sel)
        a, b = theirs[sel] - theirs[sel].mean(), ours[sel] - ours[sel].mean()
        print(f"   {group}: " + ", ".join(f"{int(n)}: {x * 100:+.1f} / {y * 100:+.1f}"
                                       for n, x, y in zip(np.array(radios)[sel], a, b)))
        print(f"     sd {np.std(a) * 100:.1f} / {np.std(b) * 100:.1f} cm, correlation {np.corrcoef(a, b)[0, 1]:+.2f}")

    print("\n3. Received-power bias within pair, flying, raw errors (cm per dB):")
    print("   link group                        n   fpp vs L   e vs L   e vs fpp   joint: e vs L, e vs fpp")
    groups = {
        "tag-anchor, drone behind the tag": d["ta"] & d["fly"] & (d["cos"] < -0.5),
        "tag-anchor, all": d["ta"] & d["fly"],
        "tag-tag": ~d["ta"] & d["fly"],
    }
    for g, m in groups.items():
        e, L, f = within_pair(d, m)
        s_fL = np.polyfit(L, f, 1)[0]
        s_eL = np.polyfit(L, e, 1)[0] * 100
        s_ef = np.polyfit(f, e, 1)[0] * 100
        X = np.stack([L, f], 1)
        j, *_ = np.linalg.lstsq(X, e, rcond=None)
        print(f"   {g:<32} {len(e):>6}   {s_fL:+6.2f}   {s_eL:+6.2f}   {s_ef:+6.2f}      {j[0] * 100:+6.2f}, {j[1] * 100:+6.2f}")
    print("   (a loss of 1 dB is -1 dB of power: free space gives fpp vs L = -1, and our bias is + per dB of loss,"
          " i.e. - per dB of power)")

    print("\n   First-path power and raw error against L, flying tag-anchor links with the drone behind the tag"
          " (pair means removed from the error):")
    m = groups["tag-anchor, drone behind the tag"]
    e_dm = d["e_raw"].copy()
    for p in np.unique(d["pair"][m]):
        k = m & (d["pair"] == p)
        e_dm[k] -= np.median(e_dm[k])
    for lo in range(0, 20, 2):
        k = m & (d["L"] >= lo) & (d["L"] < lo + 2)
        if k.sum() > 200:
            print(f"     L {lo:2d}-{lo + 2:2d} dB ({10 ** (lo / 20):.1f}-{10 ** ((lo + 2) / 20):.1f} m): "
                  f"fpp {np.median(d['fpp'][k]):6.1f} dBm (+ L: {np.median(d['fpp'][k] + d['L'][k]):6.1f}), "
                  f"error {np.median(e_dm[k]) * 100:+5.1f} cm  (n {k.sum()})")

    print("\n4. The drone's own side, flying tag-anchor links: raw / calibrated")
    print("   cos bin       fpp dBm   median error   robust sd   tails beyond 30 cm of the bin median")
    for lo, hi in ((-1, -0.5), (-0.5, 0), (0, 0.5), (0.5, 0.8), (0.8, 1.01)):
        k = d["ta"] & d["fly"] & (d["cos"] >= lo) & (d["cos"] < hi)
        er, ec = d["e_raw"][k], d["e_cal"][k]
        tail = lambda x: np.mean(np.abs(x - np.median(x)) > 0.3) * 100
        print(f"   {lo:+.1f} to {hi:+.1f}   {np.median(d['fpp'][k]):7.1f}   {np.median(er) * 100:+5.1f} / {np.median(ec) * 100:+5.1f}"
              f"   {rsd(er) * 100:5.2f} / {rsd(ec) * 100:5.2f}   {tail(er):4.1f} / {tail(ec):4.1f} %")


if __name__ == "__main__":
    main()
