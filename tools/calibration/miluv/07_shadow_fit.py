#!/usr/bin/env python3
"""Step 7: shadowing's two values on the drone body, k_l and m_l, from the real flights.

The plugin's term (docs/measurement_model.md, Direct path not
detected; there u_sh, k_sh and m_sh are o_l, k_l and m_l here): a link whose
line crosses its carrier's body (or metal), with a moving end, reads long by
o_l = m_l (h - z)+ / (phi(z)/p - z), z = Phi^-1(1 - p), p = min(1, k_l L_d),
h a unit Gaussian field. Over many positions and rooms, h at a sample is
N(0, 1), so the shadowed errors' distribution is the clear one plus o_l with
h drawn independently.

Real tag-anchor ranges while flying (flights of 04_replay.py), errors against
each pair's median while the drone is behind the tag (s < 0, as in
06_carrier_shadow.py). Shadowed: the line crosses the carrier box
(04_replay.crosses_carrier, the replay's geometry). Clear: s < 0. Per
distance bin, the model's distribution is the bin's clear errors (resampled)
plus o_l at the bin's L_d = 20 log10 max(d, 1 m); k_l and m_l minimise the
W1 between it and the shadowed errors, weighted by the bins' sizes, on a
grid. Printed: the fit, per bin the real and fitted long share (> 30 cm) and
mean excess over the clear median, and the shares by elevation (for the
replay's comparison).

Usage: python3 07_shadow_fit.py [miluv_root]   (inside the container)
"""

from __future__ import annotations

import sys
from importlib import import_module
from pathlib import Path

import numpy as np
from scipy.special import ndtri
from scipy.stats import norm

import dataset

chk = import_module("01_check")
rp = import_module("04_replay")
cs = import_module("06_carrier_shadow")
D_BINS = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 9.0)
K_GRID = np.arange(0.005, 0.0801, 0.0025)
M_GRID = np.arange(10.0, 120.1, 2.5)
LONG_CM = 30.0
QUANTILES = np.linspace(0.005, 0.995, 199)


def zone_excess(p, h):
    """o_l / m_l for unit-Gaussian draws h at share p (the plugin's zoneLevel)."""
    if p <= 0:
        return np.zeros_like(h)
    p = min(p, 0.999)
    z = ndtri(1 - p)
    return np.maximum(h - z, 0) / max(norm.pdf(z) / p - z, 1e-6)


def collect(root):
    out = {k: [] for k in ("e", "dist", "elev", "shadow", "clear")}
    for _, name in rp.flights(root):
        exp = dataset.load(name, root)
        c = lambda k: dataset.column(exp, k)
        t, fr, to = c("timestamp"), c("from_id"), c("to_id")
        e = 100 * (c("range_raw") - c("gt_range"))
        anchors = list(exp.anchors)
        ta = np.isin(fr, anchors) ^ np.isin(to, anchors)
        tag = np.where(np.isin(fr, anchors), to, fr)
        anc = np.where(np.isin(fr, anchors), fr, to)
        t, e, tag, anc, gt = t[ta], e[ta], tag[ta], anc[ta], c("gt_range")[ta]
        p_anc = chk.positions(exp, anc, t)
        s = np.empty(len(t)); el = np.empty(len(t)); fly = np.empty(len(t), bool); sh = np.empty(len(t), bool)
        for g in np.unique(tag):
            k = tag == g
            s[k], _, el[k], p = cs.side(exp, g, p_anc[k], t[k])
            fly[k] = p[:, 2] > rp.FLYING_Z_M
            sh[k] = rp.crosses_carrier(exp, g, p_anc[k], t[k])
        key = tag * 1000 + anc
        clear = fly & (s < 0)
        ref = np.full(len(t), np.nan)
        for kk in np.unique(key):
            m = (key == kk) & clear
            if m.sum() >= 10:
                ref[key == kk] = np.median(e[m])
        ok = fly & np.isfinite(ref)
        for k_, v in (("e", e - ref), ("dist", gt), ("elev", el), ("shadow", sh & ~clear), ("clear", clear)):
            out[k_].append(v[ok])
    return {k: np.concatenate(v) for k, v in out.items()}


def main():
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_DIR
    d = collect(root)
    rng = np.random.default_rng(20261225)
    bins = []
    for lo, hi in zip(D_BINS[:-1], D_BINS[1:]):
        inb = (d["dist"] >= lo) & (d["dist"] < hi)
        sh, cl = d["e"][inb & d["shadow"]], d["e"][inb & d["clear"]]
        if len(sh) < 200 or len(cl) < 200:
            continue
        ld = 20 * np.log10(max(np.median(d["dist"][inb & d["shadow"]]), 1.0))
        n = 20000
        bins.append({"lo": lo, "hi": hi, "ld": ld, "real": sh, "q": np.quantile(sh, QUANTILES),
                     "core": rng.choice(cl, n), "h": rng.standard_normal(n), "clear": cl})
    weights = np.array([len(b["real"]) for b in bins], float)
    weights /= weights.sum()

    def cost(k, m):
        w1 = [np.mean(np.abs(np.quantile(b["core"] + m * zone_excess(min(1.0, k * b["ld"]), b["h"]), QUANTILES)
                             - b["q"])) for b in bins]
        return float(np.dot(weights, w1))

    grid = np.array([[cost(k, m) for m in M_GRID] for k in K_GRID])
    i, j = np.unravel_index(np.argmin(grid), grid.shape)
    k_l, m_l = K_GRID[i], M_GRID[j]
    print(f"{int(d['shadow'].sum())} shadowed and {int(d['clear'].sum())} clear flying tag-anchor ranges "
          f"(carrier box {rp.CARRIER_SIZE_M} m, ASSUMPTION).\n")
    print(f"Fit: k_l = {k_l:.4f} per dB, m_l = {m_l:.1f} cm (weighted W1 {grid[i, j]:.2f} cm; "
          f"without the term {cost(0.0, 0.0):.2f} cm)")
    near = grid <= grid[i, j] * 1.05
    print(f"  within 5 % of the best: k_l {K_GRID[near.any(1)].min():.4f}-{K_GRID[near.any(1)].max():.4f}, "
          f"m_l {M_GRID[near.any(0)].min():.1f}-{M_GRID[near.any(0)].max():.1f}\n")
    print("By distance (shadowed against clear; fitted = clear core + o_l):")
    print("  bin       L_d dB      n  p_l   long>30 real / fitted / clear   mean excess real / fitted   W1")
    for b in bins:
        p = min(1.0, k_l * b["ld"])
        model = b["core"] + m_l * zone_excess(p, b["h"])
        w1 = np.mean(np.abs(np.quantile(model, QUANTILES) - b["q"]))
        print(f"  {b['lo']:.0f}-{b['hi']:.0f} m  {b['ld']:6.1f} {len(b['real']):7d} {p:5.2f}   "
              f"{np.mean(b['real'] > LONG_CM) * 100:5.1f} / {np.mean(model > LONG_CM) * 100:5.1f} / "
              f"{np.mean(b['clear'] > LONG_CM) * 100:5.1f} %        "
              f"{np.mean(b['real']) - np.mean(b['clear']):+6.1f} / {np.mean(model) - np.mean(b['core']):+6.1f} cm"
              f"   {w1:.2f}")
    print("\nBy elevation in the body frame, shadowed (long > 30 cm; the replay's comparison checks the model's):")
    for lo, hi in ((-90, -15), (-15, -5), (-5, 5), (5, 15), (15, 30), (30, 90)):
        k = d["shadow"] & (d["elev"] >= lo) & (d["elev"] < hi)
        if k.sum() > 100:
            print(f"  {lo:+3d} to {hi:+3d} deg  n {k.sum():6d}  long {np.mean(d['e'][k] > LONG_CM) * 100:5.1f} %")
    k = ~d["shadow"] & ~d["clear"]
    print(f"  not shadowed, drone not behind  n {k.sum():6d}  long {np.mean(d['e'][k] > LONG_CM) * 100:5.1f} %")


if __name__ == "__main__":
    main()
