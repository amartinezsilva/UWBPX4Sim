"""Step 2: estimates the noise, multipath, power bias and offsets of a TWR or TDOA recording in line of sight.

Everything comes from the error, range minus true distance (docs/measurement_model.md):

    error = offset of the pair + power bias + receiver noise + multipath error + undetected-path excess

- Power bias: slope of the error against the distance loss, within each pair.
- Offsets: the median left in each pair, at the median loss. Their spread, less what multipath gives them.
- Receiver noise: change between consecutive ranges of a pair standing still.
- Multipath error and undetected path: fitted together to the error's quantiles (how large it is) and
  its variogram (how much it differs between two positions, against how far apart they are).

A TDOA value is the difference between two links with that error each, B's minus A's ("legs" below). So
its noise and variogram are two links' worth, its tail goes both ways, and it has one offset per anchor.

Intervals (90 %): the same fits on recordings put together from resampled links and stretches of time,
widened for the few links. A term that can't be told from zero is switched off and the rest fitted again,
unless the fit gets clearly worse without it.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.special import ndtr
from scipy.stats import chi2, norm, t as student

import checks

STRETCH_S = 20.0       # resampled as a whole
RESAMPLES = 200
STILL_M = 0.05         # moved less than this in 1 s: standing still
MIN_STILL_S = 10.0
MIN_PATH_M = 50.0
MIN_SPAN_DB = 6.0
MIN_PAIRS = 6
EFFECT_CM = 0.5        # a term is off when the low end of its interval is less than this

EDGES_M = np.array([0, .075, .15, .25, .375, .55, .775, 1.1, 1.55, 2.1])    # variogram bins
QUANTILES = np.array([.01, .03, .1, .25, .4, .6, .75, .9, .95, .97, .99, .997])
# Each quantile weighs as much as the share of ranges it stands for: the few in the tails would widen the rest.
_SHARES = np.diff(np.r_[0, (QUANTILES[1:] + QUANTILES[:-1]) / 2, 1])
WEIGHTS = np.sqrt(_SHARES * len(QUANTILES))
BINS_CM = np.arange(-300, 1000.1, 0.25)
SHAPE = ("receiver_noise_stddev_cm", "multipath_stddev_cm", "multipath_length_m",
         "undetected_path_probability", "undetected_path_mean_cm")


@dataclass
class Estimate:
    key: str
    value: float | None    # None: the recording can't show it
    low: float = np.nan
    high: float = np.nan
    note: str = ""


def still(rec, k):
    """Whether all ends of a link stay where they are for 1 s around each of its ranges."""
    a, g = rec.anchor[k[0]], rec.tag[k[0]]
    ends = [a, g] + ([rec.anchor_a[k[0]]] if rec.tdoa else [])
    moved = [np.linalg.norm(rec.position(d, rec.t[k] + 0.5) - rec.position(d, rec.t[k] - 0.5), axis=1) for d in ends]
    return np.max(moved, axis=0) < STILL_M


# --- the model's quantiles and variogram -------------------------------------------------

_H = np.linspace(-6, 6, 241)
_WEIGHT = norm.pdf(_H) / norm.pdf(_H).sum()


def _zone(h, p):
    """Undetected-path excess over its mean."""
    z = norm.ppf(1 - p)
    return np.maximum(h - z, 0) / (norm.pdf(z) / p - z)


def _tabulate():
    """Half the mean squared change of _zone between two places, by p and correlation."""
    nodes, w = np.polynomial.hermite_e.hermegauss(60)
    w = w / w.sum()
    ps, rhos = np.geomspace(1e-3, 0.6, 40), 1 - np.linspace(0, 1, 41) ** 2
    out = np.empty((len(ps), len(rhos)))
    for i, p in enumerate(ps):
        a = _zone(_H, p)
        for j, r in enumerate(rhos):
            b = _zone(r * _H[:, None] + np.sqrt(1 - r * r) * nodes, p) @ w
            out[i, j] = _WEIGHT @ (a * a) - _WEIGHT @ (a * b)
    return np.log(ps), rhos[::-1], out[:, ::-1]


_TABLE = _tabulate()


def _zone_change(p, rho):
    lp, rhos, table = _TABLE
    x = np.clip(np.interp(np.log(p), lp, np.arange(len(lp))), 0, len(lp) - 1.001)
    i = int(x)
    return np.interp(rho, rhos, (1 - (x - i)) * table[i] + (x - i) * table[i + 1])


def _quantiles(sd, p, m, at):
    x = np.concatenate([np.linspace(-5 * sd, 5 * sd, 121), 5 * sd + np.geomspace(0.1, 12 * m + 1, 80)])
    cdf = ndtr((x[:, None] - m * _zone(_H, p)) / sd) @ _WEIGHT
    return np.interp(at, cdf, x)


def _quantiles_tdoa(sd, p, m, at):
    """The same for the difference of two links, whose noises together have this sd."""
    z = norm.ppf(1 - p)
    s, w = np.polynomial.legendre.leggauss(16)
    s = 2.25 * (s + 1)                                   # the excess is 0, or one of 16 values with their shares
    w = w * norm.pdf(z + s)
    size, share = np.r_[0, m * s / (norm.pdf(z) / p - z)], np.r_[1 - p, p * w / w.sum()]
    upper = np.concatenate([np.linspace(0, 5 * sd, 61), 5 * sd + np.geomspace(0.1, 12 * m + 1, 60)])
    cdf = ndtr((upper[:, None] - np.subtract.outer(size, size).ravel()) / sd) @ np.outer(share, share).ravel()
    return np.interp(at, np.r_[1 - cdf[:0:-1], cdf], np.r_[-upper[:0:-1], upper])


def model(x, dist, path, legs=1):
    """(quantiles around the median, root of the variogram at the distances) for the SHAPE values x.

    Each pair's median was removed, and with it the multipath error its places have in common:
    `path` holds distances between places of one path, which give how much that is.
    """
    sr, sm, length, p, m = x
    common = np.mean(np.exp(-path / length))
    q = (_quantiles if legs == 1 else _quantiles_tdoa)(np.sqrt(legs * (sr ** 2 + sm ** 2 * (1 - common))), p, m, np.r_[QUANTILES, 0.5])
    rho = np.exp(-dist / length)
    return q[:-1] - q[-1], np.sqrt(legs * (sr ** 2 + sm ** 2 * (1 - rho) + m ** 2 * _zone_change(p, rho)))


# --- sums per link and stretch of time, so that a resample is a weighted sum --------------

class Sums:
    """Everything the fits need, one row per unit (a link during one stretch)."""

    def __init__(self, rec):
        e = 100 * (rec.range_m - rec.truth())
        loss = rec.loss_db()
        self.legs = 2 if rec.tdoa else 1
        self.ref_db = 0.0 if rec.tdoa else float(np.median(loss))      # in TDOA it cancels
        stretch = np.unique(rec.t // STRETCH_S, return_inverse=True)[1]
        self.stretches = stretch.max() + 1
        self.links = [(a, g) for a, g, _ in rec.links()]
        self.ends = [(rec.anchor[k[0]], rec.anchor_a[k[0]] if rec.tdoa else None) for _, _, k in rec.links()]
        n_links, S = len(self.links), self.stretches
        # Regression sums: n, loss, error, loss^2, loss x error, by link and stretch.
        # Errors are clipped, so long readings carry little weight; twice, the second time around the first slope.
        self.slope = 0.0
        for _ in range(2):
            self.reg, raw = np.zeros((n_links, S, 5)), []
            clipped = checks._centred(rec, e - self.slope * loss) + self.slope * loss
            for i, (_, _, k) in enumerate(rec.links()):
                x, y = loss[k] - self.ref_db, clipped[k]
                for c, v in enumerate((np.ones(len(k)), x, y, x * x, x * y)):
                    np.add.at(self.reg[i, :, c], stretch[k], v)
                raw.append((k, stretch[k], x))
            self.slope = self.power_bias(np.ones((n_links, S)))
        # The rest works on the errors without power bias and pair medians.
        self.hist = np.zeros((n_links, S, len(BINS_CM) - 1), np.float32)
        self.pairs_n, self.pairs_sq, self.dist = (np.zeros((n_links, S, len(EDGES_M) - 1)) for _ in range(3))
        self.still_n, self.still_sq = np.zeros((n_links, S)), np.zeros((n_links, S))
        self.offset = np.zeros(n_links)
        changes, path, rng = [], [], np.random.default_rng(0)
        for i, (k, s, x) in enumerate(raw):
            y = e[k] - self.slope * x
            self.offset[i] = np.median(y)
            y = y - self.offset[i]
            np.add.at(self.hist[i], (s, np.clip(np.digitize(y, BINS_CM) - 1, 0, len(BINS_CM) - 2)), 1)
            t = rec.t[k]
            place = np.hstack([rec.position(d, t) for d in (self.ends[i][0], self.links[i][1])])
            one, other = rng.integers(len(k), size=(2, 4000))
            path.append(np.linalg.norm(place[one] - place[other], axis=1))
            rate = 1 / max(np.median(np.diff(t)), 1e-3)
            for lag in np.unique(np.geomspace(1, max(10 * rate, 2), 40).astype(int)):
                if lag >= len(k):
                    break
                far = np.linalg.norm(place[lag:] - place[:-lag], axis=1)
                b = np.digitize(far, EDGES_M) - 1
                ok = (b < len(EDGES_M) - 1) & (t[lag:] - t[:-lag] < STRETCH_S) & (far > 0.02)
                at = s[:-lag][ok], b[ok]
                np.add.at(self.pairs_n[i], at, 1)
                np.add.at(self.pairs_sq[i], at, (y[lag:] - y[:-lag])[ok] ** 2 / 2)
                np.add.at(self.dist[i], at, far[ok])
            calm = still(rec, k)
            ok = calm[1:] & calm[:-1] & (np.diff(t) < 1.0)
            changes.append((i, s[1:][ok], np.diff(y)[ok]))
        self.path = np.quantile(np.concatenate(path), np.linspace(.0025, .9975, 200))
        every = np.concatenate([c[2] for c in changes])
        if len(every):
            limit = 4 * max(checks.robust_sd(every), 1e-6)
            for i, s, d in changes:
                ok = np.abs(d) <= limit
                np.add.at(self.still_n[i], s[ok], 1)
                np.add.at(self.still_sq[i], s[ok], d[ok] ** 2 / 2)

    def power_bias(self, w):
        r = np.einsum("is,isc->ic", w, self.reg)
        n = np.maximum(r[:, 0], 1e-9)
        return float(np.sum(r[:, 4] - r[:, 1] * r[:, 2] / n) / max(np.sum(r[:, 3] - r[:, 1] ** 2 / n), 1e-9))

    def receiver_noise(self, w):
        return float(np.sqrt(np.sum(w * self.still_sq) / max(np.sum(w * self.still_n), 1) / self.legs))

    def shape(self, w, fixed, starts):
        """The SHAPE values that fit the quantiles and the variogram best, and how far off they are (rms, cm);
        `fixed` holds the ones not fitted."""
        count = np.einsum("is,isb->b", w, self.hist)
        cdf = np.r_[0, np.cumsum(count)] / count.sum()
        q = np.interp(np.r_[QUANTILES, 0.5], cdf + 1e-12 * np.arange(len(cdf)), BINS_CM)
        q = q[:-1] - q[-1]
        n, sq, far = (np.einsum("is,isb->b", w, v) for v in (self.pairs_n, self.pairs_sq, self.dist))
        ok = n > 200
        dist, v = far[ok] / n[ok], np.sqrt(sq[ok] / n[ok])
        free = [i for i, k in enumerate(SHAPE) if k not in fixed]

        def full(x):
            out = np.array([fixed.get(k, 0.0) for k in SHAPE])
            out[free] = x
            return out

        def miss(x):
            mq, mv = model(full(x), dist, self.path, self.legs)
            return np.r_[WEIGHTS * (mq - q), 2 * (mv - v)]

        if not free:
            return full([]), float(np.sqrt(np.mean(miss([]) ** 2)))
        low, high = LOW[free], HIGH[free]
        fits = [least_squares(miss, np.clip(s[free], low + 1e-3, high - 1e-3), bounds=(low, high), diff_step=1e-3,
                              x_scale=SCALE[free]) for s in starts]
        best = min(fits, key=lambda f: f.cost)
        return full(best.x), float(np.sqrt(2 * best.cost / len(best.fun)))


LOW, HIGH = np.array([.05, 0, .1, .001, 1]), np.array([30, 30, 2, .5, 150])
SCALE = np.array([3, 5, .5, .1, 20])
STARTS = (np.array([3, 5, .6, .1, 20]), np.array([3, 3, .6, .02, 40]))
NOISE, MULTIPATH, LENGTH, SHARE, MEAN = SHAPE
OFF = "off: can't be told from zero"


def _interval(best, resampled, links):
    """90 % interval; percentiles of few resampled links are too narrow, by about Student's factor."""
    widen = student.ppf(.95, links - 1) / norm.ppf(.95) * np.sqrt(links / (links - 1)) if links > 1 else 1.0
    low, high = np.quantile(resampled, (.05, .95))
    return min(best, best + widen * (low - best)), max(best, best + widen * (high - best))


def _shape(sums, weights, still_ok) -> list[Estimate]:
    """Fits SHAPE; switches off what can't be told from zero and fits the rest again."""
    ones, links = np.ones_like(weights[0]), len(sums.links)
    off = {}

    def fit(w, starts, off):
        return sums.shape(w, {**off, **({NOISE: sums.receiver_noise(w)} if still_ok else {})}, starts)

    for _ in range(3):
        best, miss = fit(ones, STARTS, off)
        x = np.array([fit(w, (best,), off)[0] for w in weights])
        # The undetected path first: if neither is clear, it would stand in for the multipath error.
        for zero, effect, resampled in (({SHARE: 0.001, MEAN: 0.0}, best[3] * best[4], x[:, 3] * x[:, 4]),
                                        ({MULTIPATH: 0.0}, best[1], x[:, 1])):
            if not zero.keys() & off.keys() and _interval(effect, resampled, links)[0] < EFFECT_CM \
                    and fit(ones, STARTS, {**off, **zero})[1] < miss + EFFECT_CM:
                off.update(zero)
                break
        else:
            break
        if MULTIPATH in off and SHARE in off:
            off[LENGTH] = 1.0
    out = []
    for i, k in enumerate(SHAPE):
        if k not in off:
            low, high = _interval(best[i], x[:, i], links)
            out.append(Estimate(k, float(best[i]), max(low, 0.0), high))
        elif k in (MULTIPATH, SHARE):
            out.append(Estimate(k, 0.0, note=OFF))
        else:
            out.append(Estimate(k, None, note="not needed"))
    if not still_ok:
        out[0].note = "imprecise: no still period"
    return out


def _per_anchor(sums):
    """TDOA: each anchor's offset, from those of the pairs (B's minus A's), and how many of them are free: a constant
    shared by all the anchors that the pairs connect can't be seen."""
    anchors = sorted({a for ends in sums.ends for a in ends})
    x = np.array([[(a == b) - float(a == other) for a in anchors] for b, other in sums.ends])
    return np.linalg.lstsq(x, sums.offset, rcond=None)[0], np.linalg.matrix_rank(x)


def _offsets(sums, shape) -> tuple[Estimate, float | None]:
    """Half the width of the uniform distribution the pairs' (in TDOA, the anchors') offsets come from, and their mean."""
    sr, sm, length, p, m = (e.value or 0.0 for e in shape)
    tdoa = sums.legs == 2
    offset, free = _per_anchor(sums) if tdoa else (sums.offset, len(sums.offset) - 1)
    mean, from_multipath = float(np.mean(offset)), 0.0
    if length:
        # What all places of a path have in common. The undetected path hardly moves a median, so it isn't in it.
        from_multipath = sm ** 2 * np.mean(np.exp(-sums.path / length))
        if p:
            mean -= float(_quantiles(np.hypot(sr, sm), p, m, 0.5))
    if tdoa:                   # each anchor's offset averages its links with all the tags, and the mean cancels
        from_multipath, mean = from_multipath / len({g for _, g in sums.links}), None
    if len(offset) < MIN_PAIRS:
        return Estimate("bias_max_cm", None), mean
    total = np.sum((offset - offset.mean()) ** 2) / free
    half, low, high = (float(np.sqrt(3 * max(v - from_multipath, 0)))
                       for v in (total, total * free / chi2.ppf(.95, free), total * free / chi2.ppf(.05, free)))
    if low == 0:
        return Estimate("bias_max_cm", 0.0, note=OFF), mean
    return Estimate("bias_max_cm", half, low, high, "bias_min_cm is the same, negative"), mean


def run(rec, has: dict) -> tuple[list[Estimate], dict]:
    """The estimates, and what isn't a preset value: the pairs' mean offset (None in TDOA) and the loss it holds at."""
    sums = Sums(rec)
    links, stretches = len(sums.links), sums.stretches
    ones, rng, weights = np.ones((links, stretches)), np.random.default_rng(0), []
    for _ in range(RESAMPLES):
        w = np.zeros_like(ones)
        for i in rng.integers(links, size=links):
            w[i] += np.bincount(rng.integers(stretches, size=stretches), minlength=stretches)
        weights.append(w)

    still_ok = has["still_s"] >= MIN_STILL_S
    if has["path_m"] >= MIN_PATH_M:
        out = _shape(sums, weights, still_ok)
    else:
        out = [Estimate(k, None) for k in SHAPE]
        if still_ok:
            best = sums.receiver_noise(ones)
            out[0] = Estimate(NOISE, best, *_interval(best, [sums.receiver_noise(w) for w in weights], links))

    slope = Estimate("power_bias_cm_per_db", None)
    if has["span_db"] >= MIN_SPAN_DB:
        slope.value = sums.slope
        slope.low, slope.high = _interval(sums.slope, [sums.power_bias(w) for w in weights], links)
        if slope.low <= 0:
            slope.value, slope.note = 0.0, OFF if slope.high >= 0 else "off: the error falls with distance, which no power bias does"
    spread, mean = _offsets(sums, out)
    return [*out, slope, spread], {"ref_db": sums.ref_db, "mean_offset_cm": mean}
