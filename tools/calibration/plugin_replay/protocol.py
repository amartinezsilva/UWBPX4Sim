"""The evaluation protocol's metrics (docs/validation.md, Method), as pure functions.

Everything here works on links: {"err": errors in cm, time-ordered; "d":
true distance m; "k": ranges received; "n": attempts, 0 if not measured}.
compare.py arranges and reports them; dataset loaders only build links.

Conventions (docs/validation.md, Data preparation and Metrics):
- gross outliers, 1 m or more from their link's median, are excluded from
  every distribution metric and counted separately (also 3 m or more);
- every link counts equally: each range is weighted by 1 / its link's
  number of ranges;
- JSD in bits, from histograms on a common grid of `bin_cm` bins;
- on quantised data (a declared output resolution `dither_cm`), the robust
  noise sd and the short-term noise are computed after adding uniform noise
  of +-half a step to every range (dithering, fixed seed), real and simulated
  alike: otherwise the median absolute deviation is a whole number of steps.
"""

from __future__ import annotations

import numpy as np
from scipy.spatial.distance import jensenshannon
from scipy.stats import wasserstein_distance

GROSS_CM = 100.0
GROSS_FAR_CM = 300.0
TAIL_SIGMAS = 5.0
JSD_FLOOR = 1e-12
DITHER_SEED = 0


# ---------------------------------------------------------------- weighted statistics

def weighted_quantile(x, w, q):
    x, w = np.asarray(x, float), np.asarray(w, float)
    order = np.argsort(x)
    x, w = x[order], w[order]
    cdf = (np.cumsum(w) - 0.5 * w) / w.sum()
    return float(np.interp(q, cdf, x))


def weighted_robust_sd(x, w) -> float:
    med = weighted_quantile(x, w, 0.5)
    return 1.4826 * weighted_quantile(np.abs(np.asarray(x) - med), w, 0.5)


def weighted_sd(x, w) -> float:
    x, w = np.asarray(x, float), np.asarray(w, float)
    mean = np.average(x, weights=w)
    return float(np.sqrt(np.average((x - mean) ** 2, weights=w)))


def weighted_ks(x, wx, y, wy) -> float:
    """Kolmogorov-Smirnov D between two weighted samples."""
    grid = np.sort(np.concatenate([x, y]))
    def cdf(v, w):
        order = np.argsort(v)
        cw = np.concatenate([[0.0], np.cumsum(np.asarray(w)[order])]) / np.sum(w)
        return cw[np.searchsorted(np.asarray(v)[order], grid, side="right")]
    return float(np.max(np.abs(cdf(x, wx) - cdf(y, wy))))


def weighted_jsd(x, wx, y, wy, bin_cm: float) -> float:
    """Jensen-Shannon divergence in bits (0-1), common grid of bin_cm bins."""
    lo = np.floor(min(np.min(x), np.min(y)) / bin_cm) * bin_cm
    hi = np.ceil(max(np.max(x), np.max(y)) / bin_cm) * bin_cm + bin_cm
    edges = np.arange(lo, hi + bin_cm / 2, bin_cm)
    p, _ = np.histogram(x, edges, weights=wx)
    q, _ = np.histogram(y, edges, weights=wy)
    p, q = p / p.sum() + JSD_FLOOR, q / q.sum() + JSD_FLOOR
    return float(jensenshannon(p, q, base=2) ** 2)   # scipy returns the distance, sqrt(JSD)


def distances(x, wx, y, wy, bin_cm: float) -> dict:
    return {"W1": float(wasserstein_distance(x, y, wx, wy)),
            "KS": weighted_ks(x, wx, y, wy),
            "JSD": weighted_jsd(x, wx, y, wy, bin_cm)}


# ---------------------------------------------------------------- per-link preparation

def prepare(links):
    """Per link: errors without gross outliers, their noise (link median
    removed), weights, consecutive differences, and the gross counts."""
    out = []
    for link in links:
        e = np.asarray(link["err"], float)
        if len(e) == 0:
            continue
        med = np.median(e)
        gross = np.abs(e - med) >= GROSS_CM
        kept = e[~gross]
        if len(kept) == 0:
            continue
        out.append({**link, "kept": kept, "noise": kept - np.median(kept),
                    "w": np.full(len(kept), 1.0 / len(kept)),
                    "diffs": np.diff(kept), "n_all": len(e),
                    "gross": int(gross.sum()),
                    "gross_far": int((np.abs(e - med) >= GROSS_FAR_CM).sum())})
    return out


def pool(prepared, field):
    if not prepared:
        return np.array([]), np.array([])
    values = np.concatenate([p[field] for p in prepared])
    weights = np.concatenate([np.full(len(p[field]), 1.0 / len(p[field])) for p in prepared if len(p[field])])
    return values, weights


# ---------------------------------------------------------------- statistics of one data set

def _dithered(prepared, step_cm: float):
    """Each link's ranges plus uniform noise of +-step/2 (fixed seed): its
    noise (median removed) and consecutive differences."""
    rng = np.random.default_rng(DITHER_SEED)
    out = []
    for p in prepared:
        k = p["kept"] + rng.uniform(-step_cm / 2, step_cm / 2, len(p["kept"]))
        out.append({"noise": k - np.median(k), "diffs": np.diff(k)})
    return out


def statistics(prepared, tail_threshold_cm: float | None = None, dither_cm: float = 0.0) -> dict:
    """The per-data-set numbers: percentiles of the absolute error, noise sd
    (robust and plain), short-term noise, outlier shares. dither_cm: the
    data's resolution, if the robust noise sd and short-term noise need
    dithering (see the module docstring); 0 for none."""
    total, wt = pool(prepared, "kept")
    noise, wn = pool(prepared, "noise")
    robust_src = _dithered(prepared, dither_cm) if dither_cm > 0 else prepared
    rnoise, wrn = pool(robust_src, "noise")
    diffs, wd = pool(robust_src, "diffs")
    n_all = sum(p["n_all"] for p in prepared)
    robust = weighted_robust_sd(rnoise, wrn)
    tail = tail_threshold_cm if tail_threshold_cm is not None else TAIL_SIGMAS * robust
    return {
        "median |e|": weighted_quantile(np.abs(total), wt, 0.5),
        "p90 |e|": weighted_quantile(np.abs(total), wt, 0.9),
        "p95 |e|": weighted_quantile(np.abs(total), wt, 0.95),
        "noise robust sd": robust,
        "noise sd": weighted_sd(noise, wn),
        "short-term noise": weighted_robust_sd(diffs, wd) / np.sqrt(2) if len(diffs) else float("nan"),
        "tail %": 100 * float(np.sum(wn[np.abs(noise) > tail]) / np.sum(wn)),
        "gross % (>=1 m)": 100 * sum(p["gross"] for p in prepared) / n_all,
        "gross % (>=3 m)": 100 * sum(p["gross_far"] for p in prepared) / n_all,
        "tail threshold": tail,
    }


def compare_sets(real, sim, bin_cm: float) -> dict:
    """Distances between two prepared data sets: total error and noise."""
    rt, wrt = pool(real, "kept"); st, wst = pool(sim, "kept")
    rn, wrn = pool(real, "noise"); sn, wsn = pool(sim, "noise")
    total = distances(rt, wrt, st, wst, bin_cm)
    noise = distances(rn, wrn, sn, wsn, bin_cm)
    return {**{f"total {k}": v for k, v in total.items()}, **{f"noise {k}": v for k, v in noise.items()}}


def summarise(values):
    """(median, 5th percentile, 95th percentile) of a metric over replicates."""
    v = np.asarray([x for x in values if x == x], float)
    if len(v) == 0:
        return (float("nan"),) * 3
    return float(np.median(v)), float(np.percentile(v, 5)), float(np.percentile(v, 95))
