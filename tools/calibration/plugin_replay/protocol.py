"""The evaluation protocol's metrics (docs/validation.md, Method), as pure functions.

Everything here works on links: {"err": errors in cm, time-ordered; "d":
true distance m; "k": ranges received; "n": attempts, 0 if not measured}.
compare.py arranges and reports them; dataset loaders only build links.

Conventions (docs/validation.md, Data preparation and Metrics):
- gross outliers, 1 m or more from their link's median, are excluded from
  every distribution metric and counted separately (also 3 m or more); in
  experiments with obstacles only those 3 m or more are excluded
  (`exclude_cm=GROSS_FAR_CM`), since blocked links' real NLOS errors reach
  1-3 m (UTIL's metal box), and the 1 m share is still counted;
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
ACF_LAGS_S = (0.1, 0.3, 1.0, 3.0, 10.0)
ACF_TOLERANCE = 0.25      # a pair counts for a lag if its time difference is within +-25 % of it
ACF_MIN_PAIRS = 5
SPEED_BANDS_MPS = (0.0, 0.1, 0.3, 0.6, 1.0, float("inf"))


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

def prepare(links, exclude_cm: float = GROSS_CM):
    """Per link: errors without gross outliers (exclude_cm or more from the
    link's median), their noise (link median removed), weights, consecutive
    differences, and the gross counts (1 m and 3 m, whatever is excluded)."""
    out = []
    for link in links:
        e = np.asarray(link["err"], float)
        if len(e) == 0:
            continue
        med = np.median(e)
        gross = np.abs(e - med) >= exclude_cm
        kept = e[~gross]
        if len(kept) == 0:
            continue
        # A segment of a moving link brings its own consecutive differences
        # (in the flight's time order); otherwise they come from its ranges.
        # (A segment's differences may span a gross outlier: those are dropped.)
        if "diffs" in link:
            diffs = np.asarray(link["diffs"], float)
            diffs = diffs[np.abs(diffs) < exclude_cm]
        else:
            diffs = np.diff(kept)
        times = np.asarray(link["t_s"], float)[~gross] if "t_s" in link else None
        speeds = np.asarray(link["speed"], float)[~gross] if "speed" in link else None
        out.append({**link, "kept": kept, "noise": kept - np.median(kept),
                    "w": np.full(len(kept), 1.0 / len(kept)), "t_kept": times, "speed_kept": speeds,
                    "diffs": diffs, "n_all": len(e),
                    "gross": int((np.abs(e - med) >= GROSS_CM).sum()),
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


def autocorrelation(prepared, lags_s=ACF_LAGS_S) -> dict:
    """Autocorrelation of the error at fixed time lags: per link, each range is
    paired with the range closest to lag seconds later (within +-ACF_TOLERANCE
    of the lag), with the link's mean removed; links with at least
    ACF_MIN_PAIRS pairs are averaged, each counting equally. NaN where no link
    has such pairs (the data's timing can't show that lag). Also the
    correlation time: where the correlation falls below 1/e, interpolated
    linearly in log(lag) between the two lags either side (the first lag
    itself, read "at most", if it's already below there), given only when every
    shorter lag was measured (else NaN); infinite if it never falls below
    within the lags."""
    out = {}
    for lag in lags_s:
        values = []
        for p in prepared:
            t = p.get("t_kept")
            if t is None or len(t) < ACF_MIN_PAIRS + 1:
                continue
            order = np.argsort(t)
            t, x = t[order], p["kept"][order] - np.mean(p["kept"])
            var = np.mean(x * x)
            if var <= 0:
                continue
            j = np.searchsorted(t, t + lag)
            j = np.clip(j, 1, len(t) - 1)
            closer = np.where(np.abs(t[j - 1] - (t + lag)) < np.abs(t[j] - (t + lag)), j - 1, j)
            ok = (np.abs(t[closer] - t - lag) <= ACF_TOLERANCE * lag) & (closer > np.arange(len(t)))
            if ok.sum() >= ACF_MIN_PAIRS:
                values.append(np.mean(x[ok] * x[closer[ok]]) / var)
        out[f"ACF {lag:g} s"] = float(np.mean(values)) if values else float("nan")
    corr_time, previous = float("inf"), None
    for lag in lags_s:
        value = out[f"ACF {lag:g} s"]
        if value != value:                 # a shorter lag not measured: can't tell
            corr_time = float("nan")
            break
        if value < np.exp(-1):
            if previous is None:           # already below at the first lag: at most that
                corr_time = lag
            else:                          # where it crosses 1/e, linear in log(lag)
                lag0, value0 = previous
                f = (value0 - np.exp(-1)) / (value0 - value)
                corr_time = float(np.exp(np.log(lag0) + f * (np.log(lag) - np.log(lag0))))
            break
        previous = (lag, value)
    out["correlation time s"] = corr_time
    return out


def motion(prepared, tail_threshold_cm: float) -> dict:
    """Experiments that move (links with a per-range speed, m/s): per speed
    band, the share of ranges beyond the tail threshold and the noise robust sd
    (link median removed), every link counting equally. Empty when no link has
    speeds."""
    if not prepared or any(p.get("speed_kept") is None for p in prepared):
        return {}
    v = np.concatenate([p["speed_kept"] for p in prepared])
    x = np.concatenate([p["noise"] for p in prepared])
    w = np.concatenate([p["w"] for p in prepared])
    out = {}
    for lo, hi in zip(SPEED_BANDS_MPS, SPEED_BANDS_MPS[1:]):
        band = f"{lo:g}-{hi:g} m/s" if hi != float("inf") else f">{lo:g} m/s"
        m = (v >= lo) & (v < hi)
        if m.sum() < 20:
            out[f"tail % {band}"] = out[f"noise robust sd {band}"] = float("nan")
            continue
        out[f"tail % {band}"] = 100 * float(np.sum(w[m][np.abs(x[m]) > tail_threshold_cm]) / np.sum(w[m]))
        out[f"noise robust sd {band}"] = weighted_robust_sd(x[m], w[m])
    return out


def statistics(prepared, tail_threshold_cm: float | None = None, dither_cm: float = 0.0,
               time_prepared=None) -> dict:
    """The per-data-set numbers: percentiles of the absolute error, noise sd
    (robust and plain), short-term noise, outlier shares. dither_cm: the
    data's resolution, if the robust noise sd and short-term noise need
    dithering (see the module docstring); 0 for none. time_prepared: the links
    for the autocorrelation, if not these (moving experiments: whole time
    series, while the other metrics use distance segments)."""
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
        **autocorrelation(time_prepared if time_prepared is not None else prepared),
        **motion(prepared, tail),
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
