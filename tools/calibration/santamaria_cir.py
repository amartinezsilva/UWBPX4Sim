#!/usr/bin/env python3
"""Channel impulse response (CIR) diagnostics on Santamaria-Pedrón et al.'s data.

Evidence for the simplification round (tools/calibration/ablation/evidence.md,
"Gaps the recorded radio data can still fill", item 1), not a calibration
step: no preset value comes from it.

Every exchange logs the receiver's CIR (1016 complex taps, about 1 ns each),
the first-path index (fp_ind, 10.6 fixed point) and the peak index (Pk_ind).
Three indicators per exchange, taken from the CIR itself, so they don't depend
on the firmware's power estimates (the DW3000's fp_pwr is under-read):
- fp/peak (dB): power at the first-path tap relative to the strongest tap.
  0 dB when the direct path is the strongest; negative when a reflection is
  stronger than the path the receiver timed on.
- peak delay (ns): from the first path to the strongest tap.
- RMS delay spread (ns): of the power above the noise floor, from the first
  path on (noise floor from the taps well before it).

Questions, on the lab and corridor surveys (static, line of sight):
1. The per-position error: each link's median error minus its anchor's median
   in that environment, which dominates the total error and which the presets
   don't model. Does it follow the link's median indicators, with the distance
   loss L = 20 log10 d partialled out? If it does, it's multipath fixed in
   space, a static image of the multipath error.
2. The tails: exchanges beyond 5 robust sd of their link's median. Long or
   short, and do they come with a change in the indicators against the
   link's own median (a different first path detected)?
3. Within a link: does an exchange's error follow its own indicators?

Usage: python3 santamaria_cir.py {dw1000|dw3000} [path/to/data.zip]
"""

from __future__ import annotations

import sys
import zipfile
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy import stats

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import santamaria  # noqa: E402

CIR_TAPS = 1016                  # logged CIR length
TAP_NS = 1e9 / (2 * 499.2e6)     # CIR tap spacing, about 1.0016 ns
NOISE_TAPS = (10, 60)            # noise floor: taps this far before the first path (start, end)
FLOOR_SD = 6.0                   # taps above this many noise sd count for the delay spread
SPREAD_TAPS = 100                # delay spread window after the first path
TAIL_SD = 5.0                    # tail threshold, as validation metric #7
MIN_EXCHANGES = 20               # per link
CORRUPT_SHORT_M = 0.5            # DW3000: more than this short is corrupted (dataset.py)
SURVEYS = ("lab", "corridor")
INDICATORS = ("fp/peak dB", "peak delay ns", "RMS spread ns")


def robust_sd(x: np.ndarray) -> float:
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


CUT = {"cir": 0}                 # exchanges whose CIR was cut (serial output), skipped


def indicators(r: dict) -> tuple[float, float, float] | None:
    if len(r.get("CIR_R", ())) != CIR_TAPS or len(r.get("CIR_I", ())) != CIR_TAPS:
        CUT["cir"] += 1
        return None
    a = np.hypot(np.asarray(r["CIR_R"], float), np.asarray(r["CIR_I"], float))
    fp = int(round(r["fp_ind"] / 64.0))
    if not NOISE_TAPS[1] < fp < len(a) - 2:
        return None
    p = a * a
    noise = a[fp - NOISE_TAPS[1]:fp - NOISE_TAPS[0]]
    floor = (np.mean(noise) + FLOOR_SD * np.std(noise)) ** 2
    pk = int(np.argmax(p))
    fp_peak = 10 * np.log10(max(p[fp], 1e-12) / p[pk])
    w = p[fp:fp + SPREAD_TAPS].copy()
    w[w < floor] = 0.0
    if w.sum() <= 0:
        return None
    t = np.arange(len(w)) * TAP_NS
    mean = np.sum(w * t) / w.sum()
    rms = np.sqrt(np.sum(w * (t - mean) ** 2) / w.sum())
    return fp_peak, (pk - r["fp_ind"] / 64.0) * TAP_NS, rms


def exchanges(chip: str, zip_path: Path):
    """(folder, file, anchor, true_m, error_m, fp/peak, peak delay, rms, peak tap - Pk_ind)."""
    z = zipfile.ZipFile(zip_path)
    geo = santamaria.Geometry(z)
    if chip == "dw3000":
        sys.path.insert(0, str(HERE / "dwm3000evb"))
        import dataset as d3  # noqa: E402
    out = []
    for folder, name, point in santamaria.log_files(z, chip):
        if folder not in SURVEYS:
            continue
        rows = santamaria.read_log(z, name)
        for anchor in sorted({int(r["Anc"]) for r in rows}):
            mine = [r for r in rows if int(r["Anc"]) == anchor]
            true_m = geo.true_m(folder, point, anchor)
            ranges = (d3.rebuilt_ranges_m(mine) if chip == "dw3000"
                      else [santamaria.ds_twr_range_m(r) for r in mine])
            for r, rng in zip(mine, ranges):
                if chip == "dw3000" and rng < true_m - CORRUPT_SHORT_M:
                    continue
                ind = indicators(r)
                if ind is None:
                    continue
                pk_check = int(np.argmax(np.hypot(r["CIR_R"], r["CIR_I"]))) - int(r["Pk_ind"])
                out.append((folder, Path(name).name, anchor, true_m, rng - true_m, *ind, pk_check))
    return out


def partial(y: np.ndarray, x: np.ndarray, z: np.ndarray) -> tuple[float, float]:
    """Spearman correlation of y and x with z (linear) removed from both."""
    def res(v):
        A = np.column_stack([np.ones_like(z), z])
        return v - A @ np.linalg.lstsq(A, v, rcond=None)[0]
    rho, p = stats.spearmanr(res(y), res(x))
    return float(rho), float(p)


def main() -> None:
    chip = sys.argv[1] if len(sys.argv) > 1 else "dw1000"
    zip_path = Path(sys.argv[2]) if len(sys.argv) > 2 else santamaria.DEFAULT_ZIP
    rows = exchanges(chip, zip_path)
    pk = np.array([r[8] for r in rows])
    print(f"{chip}: {len(rows)} exchanges with a usable CIR (lab and corridor); "
          f"{CUT['cir']} skipped with a cut CIR, {santamaria.SKIPPED['lines']} malformed lines")
    print(f"sanity: CIR peak tap equals Pk_ind in {100 * np.mean(pk == 0):.1f} %, "
          f"within 1 tap in {100 * np.mean(np.abs(pk) <= 1):.1f} %")

    by_link = defaultdict(list)
    for r in rows:
        by_link[(r[0], r[1], r[2])].append(r)
    links = []
    for (folder, _, anchor), rs in by_link.items():
        if len(rs) < MIN_EXCHANGES:
            continue
        a = np.array([r[3:8] for r in rs], float)
        links.append({"folder": folder, "anchor": anchor, "L": 20 * np.log10(a[0, 0]),
                      "err": 100 * a[:, 1], "ind": a[:, 2:5]})
    print(f"links with at least {MIN_EXCHANGES} exchanges: {len(links)}")

    print("\n1. Per-position error (link median minus its anchor's median, cm) against the"
          "\n   link's median indicators; Spearman, then with L partialled out")
    for folder in SURVEYS:
        ls = [l for l in links if l["folder"] == folder]
        anc_med = {a: np.median([np.median(l["err"]) for l in ls if l["anchor"] == a])
                   for a in {l["anchor"] for l in ls}}
        y = np.array([np.median(l["err"]) - anc_med[l["anchor"]] for l in ls])
        L = np.array([l["L"] for l in ls])
        X = np.array([np.median(l["ind"], axis=0) for l in ls])
        print(f"\n  {folder}: {len(ls)} links, per-position error robust sd {robust_sd(y):.1f} cm, "
              f"sd {np.std(y):.1f} cm; L {L.min():.0f}-{L.max():.0f} dB")
        print(f"  {'indicator':<15} {'median':>7} {'IQR':>13} {'rho':>6} {'p':>8} {'rho|L':>6} {'p':>8}")
        for k, name in enumerate(INDICATORS):
            rho, p = stats.spearmanr(y, X[:, k])
            prho, pp = partial(y, X[:, k], L)
            q1, q3 = np.percentile(X[:, k], [25, 75])
            print(f"  {name:<15} {np.median(X[:, k]):7.2f} {q1:6.2f}-{q3:6.2f} {rho:6.2f} {p:8.1e} {prho:6.2f} {pp:8.1e}")
        A = np.column_stack([np.ones(len(y)), L, X])
        fit = A @ np.linalg.lstsq(A, y, rcond=None)[0]
        A0 = np.column_stack([np.ones(len(y)), L])
        fit0 = A0 @ np.linalg.lstsq(A0, y, rcond=None)[0]
        r2 = 1 - np.var(y - fit) / np.var(y)
        r20 = 1 - np.var(y - fit0) / np.var(y)
        print(f"  linear fit on L alone: R2 {r20:.2f}; on L and the three indicators: R2 {r2:.2f}, "
              f"residual sd {np.std(y - fit):.1f} cm (from {np.std(y):.1f})")

    print("\n2. Tails: exchanges beyond 5 robust sd of their link's median")
    print("   indicator change = exchange minus its link's median indicator")
    n_all = n_tail = n_long = 0
    d_tail, d_rest, r_tail = [], [], []
    for l in links:
        res = l["err"] - np.median(l["err"])
        s = robust_sd(res)
        if s <= 0:
            continue
        tail = np.abs(res) > TAIL_SD * s
        dind = l["ind"] - np.median(l["ind"], axis=0)
        n_all += len(res)
        n_tail += int(tail.sum())
        n_long += int((res[tail] > 0).sum())
        d_tail.append(dind[tail])
        d_rest.append(dind[~tail])
        r_tail.append(res[tail])
    d_tail, d_rest, r_tail = np.vstack(d_tail), np.vstack(d_rest), np.concatenate(r_tail)
    print(f"   {n_tail} of {n_all} exchanges ({100 * n_tail / n_all:.2f} %); "
          f"{n_long} long, {n_tail - n_long} short")
    if n_tail:
        # A first path detected k ns early reads k ns x c short and moves the peak k ns later.
        jump_cm = d_tail[:, 1] * santamaria.C * 1e-7     # ns -> cm
        print(f"   tail error, median {np.median(r_tail):+.1f} cm [quartiles {np.percentile(r_tail, 25):+.1f}, "
              f"{np.percentile(r_tail, 75):+.1f}]; peak-delay change x c, median {np.median(jump_cm):+.1f} cm; "
              f"Spearman of the two {stats.spearmanr(r_tail, jump_cm)[0]:+.2f}")
    print(f"   {'indicator':<15} {'tails median':>12} {'IQR':>15} {'rest median':>11} {'IQR':>15} {'MWU p':>8}")
    for k, name in enumerate(INDICATORS):
        t, r_ = d_tail[:, k], d_rest[:, k]
        p = stats.mannwhitneyu(t, r_).pvalue if len(t) > 0 else float("nan")
        tq, rq = np.percentile(t, [25, 75]), np.percentile(r_, [25, 75])
        print(f"   {name:<15} {np.median(t):12.2f} {tq[0]:7.2f}-{tq[1]:6.2f} {np.median(r_):11.2f} "
              f"{rq[0]:7.2f}-{rq[1]:6.2f} {p:8.1e}")

    print("\n3. Within link (tails excluded): Spearman of an exchange's error against its"
          "\n   indicators, median over links [quartiles], and the share of links with p < 0.01")
    per = defaultdict(list)
    for l in links:
        res = l["err"] - np.median(l["err"])
        s = robust_sd(res)
        keep = np.abs(res) <= TAIL_SD * s if s > 0 else np.ones(len(res), bool)
        for k, name in enumerate(INDICATORS):
            x = l["ind"][keep, k]
            if np.ptp(x) == 0 or keep.sum() < MIN_EXCHANGES:
                continue
            rho, p = stats.spearmanr(res[keep], x)
            per[name].append((rho, p))
    for name in INDICATORS:
        v = np.array(per[name])
        q = np.percentile(v[:, 0], [25, 50, 75])
        print(f"   {name:<15} rho {q[1]:+.2f} [{q[0]:+.2f}, {q[2]:+.2f}], p < 0.01 in "
              f"{100 * np.mean(v[:, 1] < 0.01):.0f} % of {len(v)} links")


if __name__ == "__main__":
    main()
