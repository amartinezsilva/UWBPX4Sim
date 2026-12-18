#!/usr/bin/env python3
"""Step 7: real against simulated (06_replay.py's output).

The same checks as the DWM3000EVB preset's Figure 7, so the two read side by
side:

- error distributions (W1), raw and centred per anchor, per environment.
  "Raw" real errors have the campaign's mean offset removed (+80.9 cm, the
  four anchors' mean at 2 m, which the preset sets to zero; see the README);
- noise shape, each link's median removed (W1, KS, robust sd), with all
  anchors and without anchor 2 (about 3x noisier; the preset describes a
  typical unit);
- the spread between positions: link medians with each anchor's median
  removed (not modelled);
- received-power bias within anchor, against 20 log10(d);
- face to face, per distance;
- coverage against distance, lab and corridor.

Prints a summary and saves docs/images/dws1000_static.png. Runs inside the
container (matplotlib, scipy).

Usage: python3 07_compare.py [path/to/data.zip]
"""

from __future__ import annotations

import json
import sys
import zipfile
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np
from scipy.stats import ks_2samp, wasserstein_distance as w1

import dataset

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
SIM = HERE / "build" / "replay" / "sim.txt"
FIGURE = HERE.parents[2] / "docs" / "images" / "dws1000_static.png"
MEAN_OFFSET_CM = 80.9   # 05_bias_offsets.py: removed from the real errors (zero-mean preset)
EMPTY_FILE_ROUNDS = 20  # as 04_dropout.py
ENVS = ("lab", "corridor")


def robust_sd(x) -> float:
    x = np.asarray(x, float)
    return float(1.4826 * np.median(np.abs(x - np.median(x))))


def cat(arrays) -> np.ndarray:
    arrays = [np.asarray(a, float) for a in arrays if len(a)]
    return np.concatenate(arrays) if arrays else np.array([])


def load_real(zip_path: Path):
    """Links {(env, point, anchor): {d, err (cm, offset removed), k, n}}, and face to face {d: err}."""
    z = zipfile.ZipFile(zip_path)
    geo = dataset.Geometry(z)
    links, face = {}, defaultdict(list)
    for folder, name, point in dataset.log_files(z):
        rows = [json.loads(l) for l in z.read(name).decode(errors="replace").splitlines() if l.strip()]
        if folder == "calibration_anc0":
            d = geo.true_m(folder, point, 0)
            face[d] += [100 * (dataset.ds_twr_range_m(r) - d) - MEAN_OFFSET_CM for r in rows]
            continue
        if folder not in ENVS:
            continue
        rounds = max(r["Num"] for r in rows) + 1 if rows else EMPTY_FILE_ROUNDS
        for a in range(4):
            d = geo.true_m(folder, point, a)
            err = [100 * (dataset.ds_twr_range_m(r) - d) - MEAN_OFFSET_CM for r in rows if r["Anc"] == a]
            links[(folder, point, a)] = {"d": d, "err": np.array(err), "k": len(err), "n": rounds}
    return links, face, geo


def load_sim(geo):
    """Links {(env, point, anchor, replicate): {d, err, k, n}}, and face to face {d: err}."""
    links = defaultdict(lambda: {"err": [], "k": 0, "n": 0, "d": None})
    face = defaultdict(list)
    for line in open(SIM):
        kind, label, anchor, a3, a4 = line.split()
        position, rep = label.split("|")
        env, point = position.split("-", 1)
        if env == "face":
            if kind == "R":
                face[(float(point), int(rep))].append(float(a4) - float(a3))
            continue
        link = links[(env, point, int(anchor), int(rep))]
        if kind == "R":
            link["err"].append(float(a4) - float(a3))
        else:
            link["n"], link["k"] = int(a3), int(a4)
    for (env, point, a, _), link in links.items():
        link["d"] = geo.true_m(env, point, a)
        link["err"] = np.array(link["err"])
    return dict(links), face


def group_by(links, key):
    groups = defaultdict(list)
    for k, v in links.items():
        groups[key(k)].append(v)
    return groups


def centred(links, key):
    """Errors with each group's median removed."""
    return cat([cat([v["err"] for v in g]) - np.median(cat([v["err"] for v in g]))
                for g in group_by(links, key).values() if len(cat([v["err"] for v in g]))])


def noise(links):
    return cat([v["err"] - np.median(v["err"]) for v in links.values() if len(v["err"]) >= 5])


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
    return float(np.sum(x * y) / np.sum(x * x)), x, y


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    real, real_face, geo = load_real(zip_path)
    sim, sim_face = load_sim(geo)

    env_r = lambda k: k[0]           # noqa: E731
    anchor_r = lambda k: (k[0], k[2])          # real: per environment and anchor
    anchor_s = lambda k: (k[0], k[2], k[3])    # sim: also per replicate (its own offsets)

    print("Error distributions, W1 (cm), real against simulated:")
    print(f"  {'':<9} {'raw':>6} {'centred':>8} {'noise':>6} {'KS':>6} {'noise sd real/sim':>18}")
    for env in ENVS + ("both",):
        r = {k: v for k, v in real.items() if env == "both" or k[0] == env}
        s = {k: v for k, v in sim.items() if env == "both" or k[0] == env}
        rn, sn = noise(r), noise(s)
        print(f"  {env:<9} {w1(cat([v['err'] for v in r.values()]), cat([v['err'] for v in s.values()])):>6.2f} "
              f"{w1(centred(r, anchor_r), centred(s, anchor_s)):>8.2f} {w1(rn, sn):>6.2f} "
              f"{ks_2samp(rn, sn).statistic:>6.3f} {robust_sd(rn):>9.1f} / {robust_sd(sn):.1f}")
    r2 = {k: v for k, v in real.items() if k[2] != 2}
    s2 = {k: v for k, v in sim.items() if k[2] != 2}
    rn2, sn2 = noise(r2), noise(s2)
    print(f"  {'no anc. 2':<9} {'':>6} {'':>8} {w1(rn2, sn2):>6.2f} {ks_2samp(rn2, sn2).statistic:>6.3f} "
          f"{robust_sd(rn2):>9.1f} / {robust_sd(sn2):.1f}")

    print("\nSpread between positions (link medians, each anchor's median removed), robust sd:")
    for env in ENVS:
        r = {k: v for k, v in real.items() if k[0] == env}
        s = {k: v for k, v in sim.items() if k[0] == env}
        print(f"  {env:<9} real {robust_sd(between_link(r, anchor_r)):.1f} cm, "
              f"sim {robust_sd(between_link(s, anchor_s)):.1f} cm (not modelled)")

    print("\nReceived-power bias within anchor (cm/dB):")
    for env in ENVS:
        kr = power_slope({k: v for k, v in real.items() if k[0] == env}, anchor_r)[0]
        ks = power_slope({k: v for k, v in sim.items() if k[0] == env}, anchor_s)[0]
        print(f"  {env:<9} real {kr:+.2f}, sim {ks:+.2f}")
    kr, xr, yr = power_slope(real, anchor_r)
    ks, xs, ys = power_slope(sim, anchor_s)
    print(f"  {'both':<9} real {kr:+.2f}, sim {ks:+.2f}")

    # Each replicate has its own anchor-0 offset: the simulated noise is taken
    # around each replicate's median, and the median shown is their mean.
    print("\nFace to face (anchor 0), error median / noise robust sd (cm):")
    for d in sorted(real_face):
        r = np.array(real_face[d])
        reps = [np.array(v) for (dd, _), v in sim_face.items() if dd == d]
        s_med = float(np.mean([np.median(v) for v in reps]))
        s_sd = robust_sd(cat([v - np.median(v) for v in reps]))
        print(f"  {d:3.1f} m  real {np.median(r):+6.1f} / {robust_sd(r):3.1f}   sim {s_med:+6.1f} / {s_sd:3.1f}")

    bins = [(0, 5), (5, 10), (10, 15), (15, 20), (20, 30), (30, 45), (45, 70)]
    coverage = {env: [] for env in ENVS}
    print("\nRanges received by distance:")
    print(f"  {'dist. (m)':<10}" + "".join(f" {env + ' real':>14} {env + ' sim':>13}" for env in ENVS))
    for lo, hi in bins:
        row = f"  {lo:>2}-{hi:<7}"
        for env in ENVS:
            vals = []
            for links in (real, sim):
                g = [v for k, v in links.items() if k[0] == env and lo <= v["d"] < hi]
                vals.append(sum(v["k"] for v in g) / sum(v["n"] for v in g) if g else float("nan"))
            coverage[env].append(vals)
            row += "".join(f" {100 * x:>13.1f}%" if x == x else f" {'-':>14}" for x in vals)
        print(row)

    # Figure: same three panels as the DWM3000EVB's (Figure 7).
    real_c, sim_c = "#1f4e79", "#e07b28"
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.8))
    rn, sn = noise(real), noise(sim)
    edges = np.linspace(-15, 15, 61)
    ax[0].hist(rn, bins=edges, density=True, alpha=0.65, color=real_c, label="real")
    ax[0].hist(sn, bins=edges, density=True, alpha=0.55, color=sim_c, label="simulated")
    ax[0].set_title(f"Noise shape: W1 {w1(rn, sn):.2f} cm, KS {ks_2samp(rn, sn).statistic:.3f}")
    ax[0].set_xlabel("TWR error, link median removed [cm]")
    ax[0].set_ylabel("density")
    ax[0].legend()

    centres = np.arange(-15, 16, 3)
    for x, y, c, name, k in ((xr, yr, real_c, "real", kr), (xs, ys, sim_c, "simulated", ks)):
        cx, cy = [], []
        for lo, hi in zip(centres[:-1], centres[1:]):
            m = (x >= lo) & (x < hi)
            if m.sum() >= 5:
                cx.append(x[m].mean())
                cy.append(np.median(y[m]))
        ax[1].plot(cx, cy, "o", color=c, label=f"{name}: k = {k:+.2f} cm/dB")
        ax[1].plot([-15, 15], [-15 * k, 15 * k], "-", color=c)
    ax[1].set_title("Received-power bias (within anchor)")
    ax[1].set_xlabel("L, anchor mean removed [dB]")
    ax[1].set_ylabel("link median error, anchor mean removed [cm]")
    ax[1].legend()

    mid = [(lo + hi) / 2 for lo, hi in bins]
    for env, marker in zip(ENVS, ("s", "o")):
        ax[2].plot(mid, [100 * v[0] for v in coverage[env]], marker + "-", color=real_c, label=f"real, {env}")
        ax[2].plot(mid, [100 * v[1] for v in coverage[env]], marker + "--", color=sim_c, label=f"simulated, {env}")
    ax[2].set_title("Coverage")
    ax[2].set_xlabel("distance [m]")
    ax[2].set_ylabel("ranges received [%]")
    ax[2].set_ylim(0, 105)
    ax[2].legend(loc="lower left")
    fig.tight_layout()
    fig.savefig(FIGURE, dpi=150)
    print(f"\nFigure saved to {FIGURE}")


if __name__ == "__main__":
    main()
