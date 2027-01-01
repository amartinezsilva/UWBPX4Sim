"""Ground truth checks: errors in the positions look like UWB errors, so they come before any fit.

Each check estimates one flaw and how much of the range error it explains (its
size, cm rms). It fails when that is at least MIN_CM (MIN_DRIFT_CM for drift) and
MIN_SHARE of the error's spread: a smaller flaw is reported but wouldn't change the preset much.
What a failed check explains is removed before the next one runs.

A misplaced anchor isn't checked: in real recordings the multipath error of a
single link follows its direction as much as a 50 cm mistake would.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

MIN_CM = 1.5
MIN_SHARE = 0.35
MIN_DRIFT_CM = 5.0     # with motion capture (Pfeiffer) the links still share up to 4.3 cm; Eliko's LiDAR gives 10
MIN_ANTENNA_S = 500    # good MILUV recordings fail the antenna check in 1 of 4 or more at 3 min, 1 of 144 from here on
CLIP_SD = 4.0          # errors are clipped here, so long readings don't drive the checks
MAX_SHIFT_S = 1.0
REGIONS = 8            # parts of the space for the cross-validation
WINDOW_S = 2.5         # drift: errors are averaged over this


@dataclass
class Check:
    name: str
    failed: bool
    size_cm: float         # rms of the range error it explains
    text: str
    checked: bool = True


def robust_sd(x) -> float:
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def _centred(rec, e):
    """Errors with each pair's median removed, clipped."""
    e = e.copy()
    for _, _, k in rec.links():
        e[k] -= np.median(e[k])
    lim = CLIP_SD * robust_sd(e)
    return np.clip(e, -lim, lim)


def _error_cm(rec, shift_s=0.0):
    return 100 * (rec.range_m - rec.truth(shift_s))


def _fails(size, sd, least=MIN_CM):
    return size >= max(least, MIN_SHARE * sd)


def _regions(rec, rows):
    """Splits the ranges by where the tag was: sectors around the middle of its path, seen from the anchors."""
    p = -rec.line()[rows]
    for a in np.unique(rec.anchor[rows]):
        k = rec.anchor[rows] == a
        p[k] -= np.median(p[k], axis=0)
    axes = np.linalg.eigh(p.T @ p)[1]
    angle = np.arctan2(p @ axes[:, 1], p @ axes[:, 2])
    return (np.argsort(np.argsort(angle)) * REGIONS) // len(angle)


def _explained_cm(rec, e, columns, rows):
    """Size (cm rms) of what `columns` explain of e over `rows`, and their coefficients.

    The size is measured in parts of the space left out of the fit: the multipath error repeats with
    the place, so a fit tested where it was made would explain some of it. The offset of each pair
    and the power bias are fitted alongside.
    """
    y = e[rows]
    loss = rec.loss_db()[rows]
    pairs = np.unique(rec.pair[rows], return_inverse=True)[1]
    base = np.column_stack([np.eye(pairs.max() + 1)[pairs], loss])
    full = np.column_stack([base, columns])
    region, left = _regions(rec, rows), np.zeros(2)
    for i, x in enumerate((base, full)):
        for r in range(REGIONS):
            out = region == r
            fit = np.linalg.lstsq(x[~out], y[~out], rcond=1e-6)[0]
            left[i] += np.sum((y[out] - x[out] @ fit) ** 2)
    coef = np.linalg.lstsq(full, y, rcond=1e-6)[0][base.shape[1]:]
    return float(np.sqrt(max(left[0] - left[1], 0) / len(y))), coef


def clock(rec) -> tuple[Check, float]:
    """The shift of the poses that makes the error narrowest."""
    span = np.arange(-MAX_SHIFT_S, MAX_SHIFT_S + 1e-9, 0.02)
    links = [k for _, _, k in rec.links()]

    def spread(s):
        e = _error_cm(rec, s)
        ok = np.isfinite(e)
        parts = [e[k][ok[k]] for k in links]
        return robust_sd(np.concatenate([p - np.median(p) for p in parts if len(p)]))

    sds = np.array([spread(s) for s in span])
    now, best = sds[len(span) // 2], int(np.argmin(sds))
    size = float(np.sqrt(max(now ** 2 - sds[best] ** 2, 0)))
    failed, shift = _fails(size, sds[best]), float(span[best])
    if not failed:
        return Check("Clock offset", False, size, "ranges and positions agree in time"), 0.0
    edge = " or more" if best in (0, len(span) - 1) else ""
    return Check("Clock offset", True, size, f"the ranges are {abs(1000 * shift):.0f} ms{edge} "
                 f"{'behind' if shift < 0 else 'ahead of'} the positions: add {-shift:+.2f} s to t in poses.csv"), shift


def _without_power_bias(rec, e):
    """Pair medians and the slope with distance loss removed: near links short and far ones long would look like drift."""
    loss = rec.loss_db()
    e = e.copy()
    for _, _, k in rec.links():
        loss[k] -= np.median(loss[k])
    if (loss @ loss) > 0:
        e -= loss * (loss @ e) / (loss @ loss)
    for _, _, k in rec.links():
        e[k] -= np.median(e[k])
    return e


def antenna(rec, e) -> tuple[Check, np.ndarray]:
    """A tag's antenna not where its track says, by a constant: the error follows the direction of every link."""
    unit, pair = rec.direction(), rec.pair
    checked, found, largest, e = False, [], 0.0, e.copy()
    for tag in np.unique(rec.tag):
        rows = np.flatnonzero(rec.tag == tag)
        if len(set(pair[rows].tolist())) < 3 or len(np.unique(rec.t[rows] // 1)) < MIN_ANTENNA_S:
            continue
        checked = True
        size, delta = _explained_cm(rec, e, unit[rows], rows)
        largest = max(largest, size)
        if _fails(size, robust_sd(e[rows])):
            x, y, z = -delta
            found.append(f"{tag} by about ({x:+.0f}, {y:+.0f}, {z:+.0f}) cm")
            e[rows] -= unit[rows] @ delta
    if not checked:
        return Check("Tag antenna position", False, 0.0, f"not checked: needs {MIN_ANTENNA_S} s or more with 3 anchors", False), e
    text = "the tags' antennas are where poses.csv says" if not found else \
        "the true antenna position looks shifted for tag " + "; ".join(found)
    return Check("Tag antenna position", bool(found), largest, text), e


def drift(rec, e) -> Check:
    """Errors in a tag's position move all its links together, each by its direction; UWB errors don't."""
    unit, pair = rec.direction(), rec.pair
    num, den = [], []
    window = ((rec.t - rec.t[0]) // WINDOW_S).astype(int)
    for tag in np.unique(rec.tag):
        for w in np.unique(window[rec.tag == tag]):
            k = np.flatnonzero((rec.tag == tag) & (window == w))
            links = [k[pair[k] == a] for a in np.unique(pair[k])]
            if len(links) < 3:
                continue
            m = np.array([e[i].mean() for i in links])
            u = np.array([unit[i].mean(0) for i in links])
            c = np.triu(u @ u.T, 1)
            if rec.tdoa:                   # pairs with a common anchor share its error
                ends = [{rec.anchor[i[0]], rec.anchor_a[i[0]]} for i in links]
                c *= [[not a & b for b in ends] for a in ends]
                if not c.any():
                    continue
            num.append((w, np.sum(c * np.outer(m, m)))); den.append(np.sum(c ** 2))
    if len(num) < 8:
        return Check("Drifting ground truth", False, 0.0, "not checked: needs 20 s or more with 3 links per tag" + (", some without a common anchor" if rec.tdoa else ""), False)
    w, num, den = np.array([n[0] for n in num]), np.array([n[1] for n in num]), np.array(den)
    size = float(np.sqrt(max(num.sum() / den.sum(), 0)))
    # Resampled 20 s stretches: is it above zero?
    rng, groups = np.random.default_rng(0), [np.flatnonzero(w // 8 == g) for g in np.unique(w // 8)]
    boot = []
    for _ in range(500):
        i = np.concatenate([groups[g] for g in rng.integers(len(groups), size=len(groups))])
        boot.append(num[i].sum() / den[i].sum())
    failed = _fails(size, robust_sd(e), MIN_DRIFT_CM) and np.quantile(boot, 0.01) > 0
    text = f"all links of a tag move together, by about {size:.0f} cm: the positions drift, or the robot's own body is in the way" \
        if failed else "the links' errors are mostly independent of each other"
    return Check("Drifting ground truth", bool(failed), size, text)


def run(rec) -> list[Check]:
    first, shift = clock(rec)
    if first.failed:
        # Go on as if it were fixed: the poses moved, ranges left without one dropped.
        fixed = {k: (v if len(v) == 1 else v - [shift, 0, 0, 0]) for k, v in rec.tracks.items()}
        rec = rec.take(slice(None), fixed)
        rec = rec.take(np.isfinite(rec.truth()))
    second, e = antenna(rec, _without_power_bias(rec, _centred(rec, _error_cm(rec))))
    return [first, second, drift(rec, _without_power_bias(rec, e))]
