"""Real against simulated: the evaluation protocol (docs/validation.md, Method).

evaluate() is the standard comparison every preset uses; a dataset only
supplies links (see its loader). run() is the loader for Santamaria-Pedrón
et al.'s dataset (tools/calibration/dws1000/, dwm3000evb/). The metrics
themselves are in protocol.py. Per experiment (environment), and pooled:

- total error and noise (each link's median removed): W1, KS D and JSD
  against the real data, each simulated replicate separately, reported as
  the median and 5-95 % range over replicates;
- median, 90th and 95th percentile of the absolute error, noise robust sd
  and sd, short-term noise, tail outliers (above 5 x the real robust noise
  sd) and gross outliers (1 m or more, also 3 m or more), real and simulated;
- the spread of link medians within anchor (per-position error);
- the received-power bias within anchor, against 20 log10(d);
- face to face, per distance, where the dataset has it;
- packet reception ratio (PRR) against distance.

Gross outliers are excluded from the distribution metrics, and every link
counts equally. Saves a four-panel figure: error CDF, noise histogram,
error against L, PRR. Runs inside the container (matplotlib, scipy).
"""

from __future__ import annotations

import sys
import zipfile
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import santamaria  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import protocol as P  # noqa: E402

EMPTY_FILE_ROUNDS = 20  # empty files: the lab's nominal number of rounds
ENVS = ("lab", "corridor")
MIN_L_RANGE_DB = 3.0    # the received-power bias needs links at least this far apart in L


def robust_sd(x) -> float:
    x = np.asarray(x, float)
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def cat(arrays) -> np.ndarray:
    arrays = [np.asarray(a, float) for a in arrays if len(a)]
    return np.concatenate(arrays) if arrays else np.array([])


def load_real(dataset, zip_path: Path, mean_offset_cm: float):
    """Links {(env, point, anchor): {d, err (cm, mean offset removed), k, n}}, and
    face to face {d: err}. Errors come from dataset.load(), without exchanges it
    marks as corrupted; successes (k) and rounds (n) from the raw logs, where a
    corrupted exchange still counts as received."""
    z = zipfile.ZipFile(zip_path)
    geo = dataset.Geometry(z)
    errors, times = defaultdict(list), defaultdict(list)
    for e in dataset.load(zip_path):
        if not getattr(e, "corrupt", False):
            errors[(e.folder, e.point, e.anchor)].append(100 * e.error_m - mean_offset_cm)
            times[(e.folder, e.point, e.anchor)].append(e.t_s)
    links, face = {}, defaultdict(list)
    for folder, name, point in dataset.log_files(z):
        if folder == "calibration_anc0":
            face[geo.true_m(folder, point, 0)] += errors[(folder, point, 0)]
            continue
        if folder not in ENVS:
            continue
        rows = santamaria.read_log(z, name)
        rounds = max(r["Num"] for r in rows) + 1 if rows else EMPTY_FILE_ROUNDS
        for a in range(4):
            links[(folder, point, a)] = {"d": geo.true_m(folder, point, a),
                                         "err": np.array(errors[(folder, point, a)]),
                                         "t_s": np.array(times[(folder, point, a)]),
                                         "k": sum(r["Anc"] == a for r in rows), "n": rounds}
    return links, face, geo


def load_sim(sim_path: Path, geo=None):
    """Links {(env, point, anchor, replicate): {d, err, k, n}}, and face to face {d: err}.

    Reads the harness's M lines (each range with its time and true distance;
    the true distances are kept as truth_m, the times as t_s, and the link's d
    is their median), D lines (the true distance of each update whose range was
    dropped, kept as dropped_m) and N lines (updates, published); in TDOA the
    "distances" are the pair's true TDOA, so a TDOA loader sets d itself. R lines, from
    older harness builds (static setups, no times), take the distance from
    geo.true_m."""
    links = defaultdict(lambda: {"err": [], "k": 0, "n": 0, "d": None, "truth": [], "dropped": [], "t": []})
    face = defaultdict(list)
    for line in open(sim_path):
        fields = line.split()
        kind, label, anchor = fields[0], fields[1], fields[2]
        position, rep = label.split("|")
        env, point = position.split("-", 1)
        if env == "face":
            if kind == "R":
                face[(float(point), int(rep))].append(float(fields[4]) - float(fields[3]))
            elif kind == "M":
                face[(float(point), int(rep))].append(float(fields[5]) - float(fields[4]))
            continue
        # An anchor id (TWR), or an anchor pair "a<A>a<B>" (TDOA).
        link = links[(env, point, int(anchor) if anchor.isdigit() else anchor, int(rep))]
        if kind == "R":
            link["err"].append(float(fields[4]) - float(fields[3]))
        elif kind == "M":                     # M label anchor t truth range
            link["err"].append(float(fields[5]) - float(fields[4]))
            link["truth"].append(float(fields[4]))
            link["t"].append(float(fields[3]))
        elif kind == "D":                     # D label anchor t truth
            link["dropped"].append(float(fields[4]))
        else:
            link["n"], link["k"] = int(fields[3]), int(fields[4])
    for (env, point, a, _), link in links.items():
        if link["truth"]:
            link["truth_m"] = np.array(link["truth"]) / 100
            link["dropped_m"] = np.array(link["dropped"]) / 100
            link["t_s"] = np.array(link["t"])
            link["d"] = float(np.median(link["truth_m"]))
        else:
            link["d"] = geo.true_m(env, point, a)
        del link["truth"], link["dropped"], link["t"]
        link["err"] = np.array(link["err"])
    return dict(links), face


def segment_by_distance(links, width_m: float = 0.5):
    """Splits moving links (with per-range truth_m) into segments of true
    distance, each a link of its own (docs/validation.md, Data preparation):
    key (env, "<point>@<bin>", anchor[, replicate]). A segment keeps, as
    "diffs", the differences between each of its ranges and the link's
    previous range in time, so the short-term noise still measures the
    error's structure in time. Its attempts (n) are its ranges plus the
    link's dropped updates in the same bin, if those are known (dropped_m);
    else 0 (not measured). The segment's d is its median true distance, or
    the median of the link's per-range d_of_range if it has one (TDOA: the
    legs' distance ratio, binned by the true TDOA)."""
    out = {}
    for key, link in links.items():
        truth = link["truth_m"]
        err = np.asarray(link["err"], float)
        bins = np.floor(truth / width_m).astype(int)
        diffs = np.r_[np.nan, np.diff(err)]
        dropped = np.floor(link.get("dropped_m", np.array([])) / width_m).astype(int)
        for b in np.unique(bins):
            sel = bins == b
            seg_key = (key[0], f"{key[1]}@{b * width_m:.1f}") + tuple(key[2:])
            k = int(sel.sum())
            n = k + int((dropped == b).sum()) if "dropped_m" in link else 0
            d = diffs[sel]
            d_src = np.asarray(link["d_of_range"]) if "d_of_range" in link else truth
            out[seg_key] = {"d": float(np.median(d_src[sel])), "err": err[sel], "k": k, "n": n,
                            "diffs": d[np.isfinite(d)]}
            for per_range in ("t_s", "speed"):       # carried with each range
                if per_range in link:
                    out[seg_key][per_range] = np.asarray(link[per_range])[sel]
    return out


def group_by(links, key):
    groups = defaultdict(list)
    for k, v in links.items():
        groups[key(k)].append(v)
    return groups


def between_link(links, key):
    """Link medians with each group's (anchor's) median removed."""
    out = []
    for g in group_by(links, key).values():
        m = np.array([np.median(v["err"]) for v in g if len(v["err"]) >= 5])
        if len(m):
            out.append(m - np.median(m))
    return cat(out)


def power_slope(links, key):
    xs, ys = [], []
    for g in group_by(links, key).values():
        g = [v for v in g if len(v["err"]) >= 5]
        if len(g) < 3:
            continue
        x = np.array([20 * np.log10(v["d"]) for v in g])
        y = np.array([np.median(v["err"]) for v in g])
        xs.append(x - x.mean())
        ys.append(y - y.mean())
    x, y = cat(xs), cat(ys)
    if len(x) == 0 or np.ptp(x) < MIN_L_RANGE_DB:   # links too alike in L to measure a slope
        return float("nan"), x, y
    return float(np.sum(x * y) / np.sum(x * x)), x, y


def run(dataset, zip_path: Path, sim_path: Path, figure: Path, *,
        mean_offset_cm: float = 0.0, split_anchor: int | None = None) -> None:
    """Compares `dataset` (a calibration's dataset module) with replay.py's
    output. mean_offset_cm is removed from the real errors (a preset with a
    zero-mean offset); split_anchor, if given, is also left out in an extra
    noise row (an anchor the preset's noise wasn't fitted on)."""
    real, real_face, geo = load_real(dataset, zip_path, mean_offset_cm)
    sim, sim_face = load_sim(sim_path, geo)
    evaluate(real, real_face, sim, sim_face, figure, envs=ENVS, split_anchor=split_anchor,
             reference={"all": face_to_face_reference(dataset, zip_path)})


def face_to_face_reference(dataset, zip_path: Path, distance_m: float = 2.0):
    """Real-against-real reference for the noise: each radio face to face with
    the tag at 2 m, anchor 0 (calibration_anc0) against anchors 1-3
    (calibration_anchors). Same distance and setup, different radios: a floor
    for the noise metrics, not for the total error (the radios' offsets differ)."""
    a, b = defaultdict(list), defaultdict(list)
    for e in dataset.load(zip_path):
        if getattr(e, "corrupt", False) or e.true_m != distance_m:
            continue
        side = a if e.folder == "calibration_anc0" else b if e.folder == "calibration_anchors" else None
        if side is not None:
            side[e.anchor].append(100 * e.error_m)
    as_links = lambda d: [{"err": np.array(v), "d": distance_m, "k": len(v), "n": 0} for v in d.values()]  # noqa: E731
    return as_links(a), as_links(b), "noise"


def _select(links, env=None, rep=None, exclude_anchor=None):
    return [v for k, v in links.items()
            if (env is None or k[0] == env) and (rep is None or k[3] == rep)
            and (exclude_anchor is None or k[2] != exclude_anchor)]


def _fmt(v, digits=2):
    return "-" if v != v else f"{v:.{digits}f}"


def _report(label, real_links, sim_by_rep, bin_cm, ref=None, resolution_cm=0.0, time_links=None,
            exclude_cm=P.GROSS_CM):
    """Prints the protocol's table for one group of links; returns the real
    and pooled simulated preparations, for the figure."""
    real = P.prepare(real_links, exclude_cm)
    real_time = P.prepare(time_links[0], exclude_cm) if time_links else None
    s_real = P.statistics(real, dither_cm=resolution_cm, time_prepared=real_time)
    stats, dists = [], []
    for i, links in enumerate(sim_by_rep):
        sim = P.prepare(links, exclude_cm)
        sim_time = P.prepare(time_links[1][i], exclude_cm) if time_links else None
        stats.append(P.statistics(sim, s_real["tail threshold"], dither_cm=resolution_cm, time_prepared=sim_time))
        dists.append(P.compare_sets(real, sim, bin_cm))
    d_ref = P.compare_sets(P.prepare(ref[0], exclude_cm), P.prepare(ref[1], exclude_cm), bin_cm) if ref else {}
    if ref and len(ref) > 2 and ref[2] == "noise":    # a reference valid for the noise only
        d_ref = {k: v for k, v in d_ref.items() if k.startswith("noise")}
    print(f"\n{label}: {len(real)} real links, {len(sim_by_rep)} simulated replicates; "
          f"JSD bins {bin_cm:.2f} cm; tail threshold {s_real['tail threshold']:.1f} cm")
    print(f"  {'metric':<22} {'real':>8} {'simulated: median [5-95 %]':>30} {'real vs real':>13}")
    for key in dists[0]:
        m, lo, hi = P.summarise([d[key] for d in dists])
        print(f"  {key:<22} {'':>8} {_fmt(m, 3):>12} [{_fmt(lo, 3)}, {_fmt(hi, 3)}] {_fmt(d_ref.get(key, float('nan')), 3):>13}")
    for key in s_real:
        if key == "tail threshold":
            continue
        m, lo, hi = P.summarise([s[key] for s in stats])
        print(f"  {key:<22} {_fmt(s_real[key]):>8} {_fmt(m):>12} [{_fmt(lo)}, {_fmt(hi)}]")
    return real, dists


def evaluate(real, real_face, sim, sim_face, figure: Path, *, envs=ENVS, split_anchor: int | None = None,
             resolution_cm=None, reference=None, time_links=None, exclude_cm=P.GROSS_CM,
             quantity: str = "TWR", bin_min_links: int = 5) -> None:
    """The standard comparison (docs/validation.md, Method), for any dataset.

    real: {(env, point, anchor): {d, err (cm, time-ordered), k, n}}; sim: the
    same keyed by (env, point, anchor, replicate), as load_sim() returns. A
    link with n = 0 has no measured attempts: its PRR reads "not measured".
    real_face / sim_face: face-to-face errors {d: [cm]} / {(d, replicate): [cm]},
    or empty. resolution_cm: the data's output resolution if its ranges are
    quantised, one value or {env: value}: the JSD bins are this wide (at
    least 1 cm), and the robust noise sd and short-term noise are dithered by
    it; None for unquantised data (1 cm bins, no dithering). reference: optional {group: (links A,
    links B[, "noise"])}, two real subsets that should agree, for the
    real-against-real column (group: an environment or "all"); with "noise",
    only the noise distances are shown (the subsets differ in offsets). split_anchor: an anchor also left out in an extra group (one the
    preset's noise wasn't fitted on). time_links: optional (real, sim) links,
    keyed like real and sim, for the autocorrelation (moving experiments: whole
    time series, when real and sim are distance segments). exclude_cm: how far
    from its link's median an error is excluded as gross (P.GROSS_FAR_CM in
    experiments with obstacles). quantity: "TWR" or "TDOA", for the figure's
    labels; for TDOA a link's d is the ratio of its two legs' distances,
    d_B / d_A, so that 20 log10(d) is L_B - L_A (the power difference the
    received-power bias acts on). bin_min_links: links a bin of the error-
    against-L panel needs to be drawn (lower it for data with few links)."""
    reps = sorted({k[3] for k in sim})
    res_of = ((lambda env: resolution_cm.get(env, 0.0)) if isinstance(resolution_cm, dict)
              else (lambda env: resolution_cm or 0.0))
    # Histogram bins: 1 cm, or on quantised data a whole number of steps of at
    # least 1 cm (a bin holding 2 or 3 steps in turn would alias).
    bins_of = lambda env: (np.ceil(1.0 / res_of(env) - 1e-9) * res_of(env) if res_of(env) > 0  # noqa: E731
                           else 1.0)
    groups = [(env, env) for env in envs] + ([("all", None)] if len(envs) > 1 else [])
    figure_data = None
    for label, env in groups:
        b = bins_of(env) if env else max(bins_of(e) for e in envs)
        ref = (reference or {}).get(label)
        res = res_of(env) if env else max(res_of(e) for e in envs)
        tl = ((_select(time_links[0], env), [_select(time_links[1], env, r) for r in reps])
              if time_links else None)
        real_prep, dists = _report(label, _select(real, env), [_select(sim, env, r) for r in reps], b, ref, res, tl,
                                   exclude_cm)
        if env is None or len(envs) == 1:
            figure_data = (real_prep, dists, b)
    if split_anchor is not None:
        _report(f"all without anchor {split_anchor}", _select(real, exclude_anchor=split_anchor),
                [_select(sim, rep=r, exclude_anchor=split_anchor) for r in reps], max(bins_of(e) for e in envs),
                exclude_cm=exclude_cm)

    anchor_r = lambda k: (k[0], k[2])          # noqa: E731  real: per environment and anchor
    anchor_s = lambda k: (k[0], k[2], k[3])    # noqa: E731  sim: also per replicate (its own offsets)

    print("\nSpread between positions (link medians, each anchor's median removed), robust sd:")
    for env in envs:
        r = {k: v for k, v in real.items() if k[0] == env}
        s = {k: v for k, v in sim.items() if k[0] == env}
        print(f"  {env:<9} real {robust_sd(between_link(r, anchor_r)):.1f} cm, "
              f"sim {robust_sd(between_link(s, anchor_s)):.1f} cm (not modelled)")

    print("\nReceived-power bias within anchor (cm/dB):")
    for env in envs:
        kr = power_slope({k: v for k, v in real.items() if k[0] == env}, anchor_r)[0]
        ks = power_slope({k: v for k, v in sim.items() if k[0] == env}, anchor_s)[0]
        print(f"  {env:<9} real {kr:+.2f}, sim {ks:+.2f}")
    kr, xr, yr = power_slope(real, anchor_r)
    ks, xs, ys = power_slope(sim, anchor_s)
    if len(envs) > 1:
        print(f"  {'all':<9} real {kr:+.2f}, sim {ks:+.2f}")

    # Each replicate has its own anchor-0 offset: the simulated noise is taken
    # around each replicate's median, and the median shown is their mean.
    if real_face:
        print("\nFace to face (anchor 0), error median / noise robust sd (cm):")
    for d in sorted(real_face):
        r = np.array(real_face[d])
        reps_d = [np.array(v) for (dd, _), v in sim_face.items() if dd == d]
        s_med = float(np.mean([np.median(v) for v in reps_d]))
        s_sd = robust_sd(cat([v - np.median(v) for v in reps_d]))
        print(f"  {d:3.1f} m  real {np.median(r):+6.1f} / {robust_sd(r):3.1f}   sim {s_med:+6.1f} / {s_sd:3.1f}")

    bins = [(0, 5), (5, 10), (10, 15), (15, 20), (20, 30), (30, 45), (45, 70)]
    prr = {env: [] for env in envs}
    print("\nPacket reception ratio by distance (- : no links, or attempts not measured):")
    print(f"  {'dist. (m)':<10}" + "".join(f" {env + ' real':>14} {env + ' sim':>13}" for env in envs))
    for lo, hi in bins:
        row = f"  {lo:>2}-{hi:<7}"
        for env in envs:
            vals = []
            for links in (real, sim):
                g = [v for k, v in links.items() if k[0] == env and lo <= v["d"] < hi and v["n"] > 0]
                vals.append(sum(v["k"] for v in g) / sum(v["n"] for v in g) if g else float("nan"))
            prr[env].append(vals)
            row += "".join(f" {100 * x:>13.1f}%" if x == x else f" {'-':>14}" for x in vals)
        print(row)

    # Figure: four panels (docs/validation.md, Reporting).
    real_prep, dists, b = figure_data
    sim_prep = P.prepare(_select(sim, None if len(envs) > 1 else envs[0]), exclude_cm)
    real_c, sim_c = "#1f4e79", "#e07b28"
    fig, ax = plt.subplots(1, 4, figsize=(21, 4.8))

    rt, wrt = P.pool(real_prep, "kept"); st, wst = P.pool(sim_prep, "kept")
    for x, w, c, name in ((rt, wrt, real_c, "real"), (st, wst, sim_c, "simulated")):
        order = np.argsort(x)
        ax[0].step(x[order], np.cumsum(w[order]) / w.sum(), where="post", color=c, label=name)
    # Range: each data set's own 0.5-99.5 % (link-weighted), so neither side's tails are cut.
    lo = min(P.weighted_quantile(rt, wrt, 0.005), P.weighted_quantile(st, wst, 0.005))
    hi = max(P.weighted_quantile(rt, wrt, 0.995), P.weighted_quantile(st, wst, 0.995))
    ax[0].set_xlim(lo - 5, hi + 5)
    w1m = P.summarise([d["total W1"] for d in dists])[0]
    jsm = P.summarise([d["total JSD"] for d in dists])[0]
    ax[0].set_title(f"Error CDF: W1 {w1m:.2f} cm, JSD {jsm:.3f}")
    ax[0].set_xlabel(f"{quantity} error [cm]"); ax[0].set_ylabel("cumulative share"); ax[0].legend()

    rn, wrn = P.pool(real_prep, "noise"); sn, wsn = P.pool(sim_prep, "noise")
    half = max(15.0, 4 * P.weighted_robust_sd(rn, wrn))   # at least +-15 cm, else +-4 robust sd
    edges = np.arange(-half, half + b, b)
    ax[1].hist(rn, bins=edges, weights=wrn, density=True, alpha=0.65, color=real_c, label="real")
    ax[1].hist(sn, bins=edges, weights=wsn, density=True, alpha=0.55, color=sim_c, label="simulated")
    w1n, ksn, jsn = (P.summarise([d[f"noise {m}"] for d in dists])[0] for m in ("W1", "KS", "JSD"))
    ax[1].set_title(f"Noise: W1 {w1n:.2f} cm, KS {ksn:.3f}, JSD {jsn:.3f}")
    ax[1].set_xlabel(f"{quantity} error, link median removed [cm]"); ax[1].set_ylabel("density"); ax[1].legend()

    centres = np.arange(-15, 16, 3)
    for x, y, c, name, k in ((xr, yr, real_c, "real", kr), (xs, ys, sim_c, "simulated", ks)):
        if k != k:
            continue
        cx, cy = [], []
        for lo, hi in zip(centres[:-1], centres[1:]):
            m = (x >= lo) & (x < hi)
            if m.sum() >= bin_min_links:
                cx.append(x[m].mean())
                cy.append(np.median(y[m]))
        ax[2].plot(cx, cy, "o", color=c, label=f"{name}: k = {k:+.2f} cm/dB")
        ax[2].plot([-15, 15], [-15 * k, 15 * k], "-", color=c)
    ax[2].set_title("Error against L (within anchor)")
    ax[2].set_xlabel("L, anchor mean removed [dB]" if quantity == "TWR" else "L_B - L_A, pair mean removed [dB]")
    ax[2].set_ylabel("link median error, anchor mean removed [cm]")
    if kr == kr or ks == ks:
        ax[2].legend()
    else:
        ax[2].text(0.5, 0.5, f"not measurable:\nlinks span under {MIN_L_RANGE_DB:.0f} dB in L",
                   ha="center", va="center", transform=ax[2].transAxes)

    mid = [(lo + hi) / 2 for lo, hi in bins]
    for env, marker in zip(envs, ("s", "o", "^", "D")):
        ax[3].plot(mid, [100 * v[0] for v in prr[env]], marker + "-", color=real_c, label=f"real, {env}")
        ax[3].plot(mid, [100 * v[1] for v in prr[env]], marker + "--", color=sim_c, label=f"simulated, {env}")
    ax[3].set_title("Packet reception ratio")
    ax[3].set_xlabel("distance [m]")
    ax[3].set_ylabel("PRR [%]")
    ax[3].set_ylim(0, 105)
    if any(x == x for env in envs for v in prr[env] for x in v):
        ax[3].legend(loc="lower left")
    else:
        ax[3].cla()
        ax[3].set_title("Packet reception ratio")
        ax[3].text(0.5, 0.5, "not measured", ha="center", va="center", transform=ax[3].transAxes)
        ax[3].set_xticks([]); ax[3].set_yticks([])
    fig.tight_layout()
    fig.savefig(figure, dpi=150)
    print(f"\nFigure saved to {figure}")
