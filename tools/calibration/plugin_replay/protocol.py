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
- on quantised data (a declared output resolution `dither_cm`), the robust
  noise sd, the short-term noise and the asymmetry are computed after adding uniform noise
  of +-half a step to every range (dithering, fixed seed), real and simulated
  alike: otherwise the median absolute deviation is a whole number of steps.
"""

from __future__ import annotations

import numpy as np
from scipy.stats import wasserstein_distance

GROSS_CM = 100.0
GROSS_FAR_CM = 300.0
TAIL_SIGMAS = 5.0
DITHER_SEED = 0
CORR_LAGS_M = (0.1, 0.3, 1.0)
CORR_TOLERANCE = 0.25     # a pair counts for a lag if its path difference is within +-25 % of it
CORR_MIN_PAIRS = 5
CORR_MAX_GAP_S = 2.0      # the path isn't known across a longer gap between ranges
MOVING_MPS = 0.1          # either end at least this fast: moving (metric 12)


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


def weighted_ks(x, wx, y, wy) -> float:
    """Kolmogorov-Smirnov D between two weighted samples."""
    grid = np.sort(np.concatenate([x, y]))
    def cdf(v, w):
        order = np.argsort(v)
        cw = np.concatenate([[0.0], np.cumsum(np.asarray(w)[order])]) / np.sum(w)
        return cw[np.searchsorted(np.asarray(v)[order], grid, side="right")]
    return float(np.max(np.abs(cdf(x, wx) - cdf(y, wy))))


def distances(x, wx, y, wy) -> dict:
    return {"W1": float(wasserstein_distance(x, y, wx, wy)), "KS": weighted_ks(x, wx, y, wy)}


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


def path_travelled(t, speed):
    """Distance travelled (m) at each range, integrating the speed between
    consecutive ranges (trapezoid), and each range's stretch id: a gap over
    CORR_MAX_GAP_S, across which the path isn't known, starts a new stretch."""
    dt = np.diff(t)
    step = 0.5 * (speed[1:] + speed[:-1]) * dt
    gap = dt > CORR_MAX_GAP_S
    step[gap] = 0.0
    return np.r_[0.0, np.cumsum(step)], np.r_[0, np.cumsum(gap)]


def spatial_correlation(prepared, lags_m=CORR_LAGS_M) -> dict:
    """Metric 10: correlation of the error between ranges of one link that
    are lag metres apart along the path travelled relative to the anchor
    (path_travelled; within +-CORR_TOLERANCE of the lag, within one
    stretch), each range paired with the closest such range later on, the
    link's mean removed; links with at least CORR_MIN_PAIRS pairs averaged,
    each counting equally. Needs per-range times and speeds (moving
    experiments); NaN otherwise. Also the correlation length: where the
    correlation falls below 1/e, linear in log(lag) between the lags either
    side ("at most" the first lag if already below there), infinite if it
    never does within the lags, NaN if a shorter lag wasn't measured."""
    out = {}
    for lag in lags_m:
        values = []
        for p in prepared:
            t, v = p.get("t_kept"), p.get("speed_kept")
            if t is None or v is None or len(t) < CORR_MIN_PAIRS + 1:
                continue
            order = np.argsort(t)
            t, v, x = t[order], v[order], p["kept"][order] - np.mean(p["kept"])
            var = np.mean(x * x)
            if var <= 0:
                continue
            s, stretch = path_travelled(t, v)
            pairs_i, pairs_j = [], []
            for sid in np.unique(stretch):
                idx = np.flatnonzero(stretch == sid)
                ss = s[idx]
                if len(ss) < 2:
                    continue
                j = np.clip(np.searchsorted(ss, ss + lag), 1, len(ss) - 1)
                closer = np.where(np.abs(ss[j - 1] - ss - lag) < np.abs(ss[j] - ss - lag), j - 1, j)
                ok = (np.abs(ss[closer] - ss - lag) <= CORR_TOLERANCE * lag) & (closer > np.arange(len(ss)))
                pairs_i.append(idx[ok]); pairs_j.append(idx[closer[ok]])
            if pairs_i:
                i, j = np.concatenate(pairs_i), np.concatenate(pairs_j)
                if len(i) >= CORR_MIN_PAIRS:
                    values.append(np.mean(x[i] * x[j]) / var)
        out[f"corr {lag:g} m"] = float(np.mean(values)) if values else float("nan")
    length, previous = float("inf"), None
    for lag in lags_m:
        value = out[f"corr {lag:g} m"]
        if value != value:
            length = float("nan")
            break
        if value < np.exp(-1):
            if previous is None:
                length = lag
            else:
                lag0, value0 = previous
                f = (value0 - np.exp(-1)) / (value0 - value)
                length = float(np.exp(np.log(lag0) + f * (np.log(lag) - np.log(lag0))))
            break
        previous = (lag, value)
    out["correlation length m"] = length
    return out


def moving_tails(prepared, tail_threshold_cm: float) -> dict:
    """Metric 12: the tail share (metric 7's threshold) with either end
    moving (speed at least MOVING_MPS) and with both still, every link
    counting equally. NaN where no link has speeds, or fewer than 20 ranges."""
    if not prepared or any(p.get("speed_kept") is None for p in prepared):
        return {"tail % moving": float("nan"), "tail % still": float("nan")}
    v = np.concatenate([p["speed_kept"] for p in prepared])
    x = np.concatenate([p["noise"] for p in prepared])
    w = np.concatenate([p["w"] for p in prepared])
    out = {}
    for name, m in (("moving", v >= MOVING_MPS), ("still", v < MOVING_MPS)):
        out[f"tail % {name}"] = (100 * float(np.sum(w[m][np.abs(x[m]) > tail_threshold_cm]) / np.sum(w[m]))
                                 if m.sum() >= 20 else float("nan"))
    return out


def asymmetry(noise, w) -> float:
    """Metric 9: quantile skew of the noise, (p95 + p5 - 2 p50) / (p95 - p5)."""
    p5, p50, p95 = (weighted_quantile(noise, w, q) for q in (0.05, 0.5, 0.95))
    return (p95 + p5 - 2 * p50) / (p95 - p5) if p95 > p5 else float("nan")


def statistics(prepared, tail_threshold_cm: float | None = None, dither_cm: float = 0.0,
               time_prepared=None) -> dict:
    """The per-data-set metrics 4-10 and 12 (docs/validation.md, Metrics).
    dither_cm: the data's resolution, if the robust noise sd and short-term
    noise need dithering (see the module docstring); 0 for none.
    time_prepared: the links for the spatial correlation, if not these
    (moving experiments: whole time series, while the other metrics use
    distance segments)."""
    total, wt = pool(prepared, "kept")
    noise, wn = pool(prepared, "noise")
    robust_src = _dithered(prepared, dither_cm) if dither_cm > 0 else prepared
    rnoise, wrn = pool(robust_src, "noise")
    diffs, wd = pool(robust_src, "diffs")
    n_all = sum(p["n_all"] for p in prepared)
    robust = weighted_robust_sd(rnoise, wrn)
    tail = tail_threshold_cm if tail_threshold_cm is not None else TAIL_SIGMAS * robust
    return {
        "p95 |e|": weighted_quantile(np.abs(total), wt, 0.95),
        "noise robust sd": robust,
        "short-term noise": weighted_robust_sd(diffs, wd) / np.sqrt(2) if len(diffs) else float("nan"),
        "tail %": 100 * float(np.sum(wn[np.abs(noise) > tail]) / np.sum(wn)),
        "gross % (>=1 m)": 100 * sum(p["gross"] for p in prepared) / n_all,
        "gross % (>=3 m)": 100 * sum(p["gross_far"] for p in prepared) / n_all,
        "asymmetry": asymmetry(rnoise, wrn),
        "tail threshold": tail,
        **spatial_correlation(time_prepared if time_prepared is not None else prepared),
        **moving_tails(prepared, tail),
    }


def compare_sets(real, sim) -> dict:
    """Metrics 1-3: distances between two prepared data sets, total error and noise."""
    rt, wrt = pool(real, "kept"); st, wst = pool(sim, "kept")
    rn, wrn = pool(real, "noise"); sn, wsn = pool(sim, "noise")
    total = distances(rt, wrt, st, wst)
    noise = distances(rn, wrn, sn, wsn)
    return {**{f"total {k}": v for k, v in total.items()}, **{f"noise {k}": v for k, v in noise.items()}}


def summarise(values):
    """(median, 5th percentile, 95th percentile) of a metric over replicates."""
    v = np.asarray([x for x in values if x == x], float)
    if len(v) == 0:
        return (float("nan"),) * 3
    return float(np.median(v)), float(np.percentile(v, 5)), float(np.percentile(v, 95))
