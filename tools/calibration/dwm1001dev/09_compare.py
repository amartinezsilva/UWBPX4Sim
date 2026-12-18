#!/usr/bin/env python3
"""Step 9: real against simulated, Cases I and III (08_replay.py's output).

Case I, facing each other, per distance (1-50 m):
- error shape: each series' medians with their median over 1-16 m removed,
  so the pair's offset cancels (real: one pair; simulated: each replicate has
  its own random pair offset) and only the change with distance is left;
- the slope against 20 log10(d) over 1-16 m (Theil-Sen);
- noise: sd within 30 cm of the setting's median (real: the three 0-degree
  settings pooled, as in step 2);
- the share of ranges received (simulated only: the data doesn't log failures).

Case III, the 84 pairs (3 layouts):
- slope of the pair medians against 20 log10(d) (least squares);
- spread of the pair medians around that line: offsets between pairs plus
  the per-position error, which the plugin doesn't model;
- noise per pair (median over pairs of each pair's sd);
- the share of ranges received.

Saves docs/images/dwm1001dev_static.png (three panels: Case I error shape,
Case III pair medians, Case I noise and ranges received).

Runs inside the container (ROS 2 for the poses, numpy).

Usage: python3 09_compare.py [dataset dir, default ~/datasets/tiers_uwb]
"""

from __future__ import annotations

import math
import statistics
import sys
from collections import defaultdict
from itertools import combinations
from pathlib import Path

import matplotlib
import numpy as np

import bags
import dataset

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = Path(__file__).resolve().parent
SIM = HERE / "build" / "replay" / "sim.txt"
FIGURE = HERE.parents[2] / "docs" / "images" / "dwm1001dev_static.png"
GROSS_CM = 30.0


def sd_within(errs):
    med = np.median(errs)
    kept = [e for e in errs if abs(e - med) <= GROSS_CM]
    return float(np.std(kept, ddof=1))


def theil_sen(x, y):
    return statistics.median((y[j] - y[i]) / (x[j] - x[i]) for i, j in combinations(range(len(x)), 2))


def load_sim():
    """({label: {anchor: [errors cm]}}, {label: {anchor: (updates, published)}}), label = 'name|rep'."""
    errs, counts = defaultdict(lambda: defaultdict(list)), defaultdict(dict)
    for line in open(SIM):
        kind, label, anchor, a, b = line.split()
        if kind == "R":
            errs[label][int(anchor)].append(float(b) - float(a))
        else:
            counts[label][int(anchor)] = (int(a), int(b))
    return errs, counts


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else bags.DEFAULT_DIR
    sim, counts = load_sim()
    reps = sorted({int(k.split("|")[1]) for k in sim})

    # ---------------- Case I
    real = defaultdict(list)
    for r in dataset.load(root / "final_data.csv"):
        if r.angle_deg == 0.0:
            real[r.nominal_m].append((r.plane, 100 * r.error_m))
    dists = sorted(real)
    near = [d for d in dists if d <= 16]
    real_med = {d: statistics.median(statistics.median(e for p, e in real[d] if p == pl)
                                     for pl in ("yaw", "pitch", "roll")) for d in dists}
    real_noise = {}
    for d in dists:
        pooled = []
        for pl in ("yaw", "pitch", "roll"):
            e = [x for p, x in real[d] if p == pl]
            med = statistics.median(e)
            pooled += [x - med for x in e if abs(x - med) <= GROSS_CM]
        real_noise[d] = statistics.stdev(pooled)
    sim_med = {rep: {d: float(np.median(sim[f"case1-{d:g}|{rep}"][0])) for d in dists} for rep in reps}
    # Noise pooled over replicates (each one's median removed): at the longest
    # distances a replicate has only a few ranges, too few for its own sd.
    sim_noise = {d: sd_within(np.concatenate([np.array(sim[f"case1-{d:g}|{rep}"][0]) -
                                              np.median(sim[f"case1-{d:g}|{rep}"][0])
                                              for rep in reps if sim[f"case1-{d:g}|{rep}"][0]]))
                 for d in dists}
    sim_recv = {d: sum(counts[f"case1-{d:g}|{rep}"][0][1] for rep in reps) /
                   sum(counts[f"case1-{d:g}|{rep}"][0][0] for rep in reps) for d in dists}

    c_real = statistics.median(real_med[d] for d in near)
    print("Case I, facing each other: error shape (median over 1-16 m removed), noise, ranges received")
    print(f"  {'dist.':>5} {'shape real':>10} {'shape sim':>10} {'noise real':>10} {'noise sim':>10} {'received sim':>13}")
    shape_real, shape_sim_all = [], []
    for d in dists:
        shape_sim = statistics.median(sim_med[rep][d] - statistics.median(sim_med[rep][x] for x in near) for rep in reps)
        shape_real.append(real_med[d] - c_real); shape_sim_all.append(shape_sim)
        print(f"  {d:>4.0f}m {real_med[d] - c_real:>+10.1f} {shape_sim:>+10.1f} {real_noise[d]:>10.2f} "
              f"{sim_noise[d]:>10.2f} {100 * sim_recv[d]:>12.1f}%")
    x = [20 * math.log10(d) for d in near]
    k_real = theil_sen(x, [real_med[d] for d in near])
    k_sim = statistics.median(theil_sen(x, [sim_med[rep][d] for d in near]) for rep in reps)
    print(f"  slope over 1-16 m (Theil-Sen): real {k_real:+.2f}, simulated {k_sim:+.2f} cm/dB")

    # ---------------- Case III
    real_pairs = []   # (loss, median, sd)
    real_missed = real_rounds = 0
    for db in sorted((root / "case_3").glob("*/*.db3")):
        ranges, poses = bags.read(db)
        pos = {int(b.removeprefix("turtlebot")): [statistics.median(p[c] for p in ps) for c in (1, 2, 3)]
               for b, ps in poses.items()}
        for (i, j), rs in ranges.items():
            d = math.dist(pos[i], pos[j])
            e = [100 * (r - d) for _, r in rs]
            real_pairs.append((20 * math.log10(d), statistics.median(e), sd_within(e)))
            # Missed rounds, as in steps 5-6: gaps longer than the pair's usual period.
            dt = np.diff([t for t, _ in rs])
            missed = np.maximum(np.round(dt / np.median(dt)) - 1, 0)
            real_missed += missed.sum(); real_rounds += missed.sum() + len(dt)
    lr = np.array([p[0] for p in real_pairs]); mr = np.array([p[1] for p in real_pairs])
    k_r, b_r = np.polyfit(lr, mr, 1)

    k_s, spread_s, noise_s, upd, pub = [], [], [], 0, 0
    sim_points = []   # per replicate: (loss, pair median minus the replicate's mean)
    # Case III's simulated ranges with their true distances, per replicate.
    by_rep = defaultdict(lambda: defaultdict(list))   # rep -> (label, anchor) -> [(true cm, error cm)]
    for line in open(SIM):
        kind, label, anchor, a, b = line.split()
        if kind == "R" and label.startswith("case3-"):
            name, rep = label.split("|")
            by_rep[int(rep)][(name, int(anchor))].append((float(a), float(b) - float(a)))
    for rep, pairs in by_rep.items():
        ls = np.array([20 * math.log10(v[0][0] / 100) for v in pairs.values()])
        ms = np.array([np.median([e for _, e in v]) for v in pairs.values()])
        k, b = np.polyfit(ls, ms, 1)
        k_s.append(k)
        spread_s.append(np.std(ms - (k * ls + b), ddof=2))
        sim_points.append((ls, ms - ms.mean()))
        noise_s += [sd_within([e for _, e in v]) for v in pairs.values()]
    for label, by_anchor in counts.items():
        if label.startswith("case3-"):
            for u, p in by_anchor.values():
                upd += u; pub += p

    print(f"\nCase III, {len(real_pairs)} real pairs; simulated {len(reps)} replicates:")
    print(f"  slope of pair medians against 20 log10(d): real {k_r:+.2f}, simulated {np.median(k_s):+.2f} cm/dB "
          f"(replicates {np.percentile(k_s, 10):+.2f} to {np.percentile(k_s, 90):+.2f})")
    print(f"  spread of pair medians around the line: real {np.std(mr - (k_r * lr + b_r), ddof=2):.1f} cm, "
          f"simulated {np.median(spread_s):.1f} cm (pair offsets only; the per-position error isn't modelled)")
    print(f"  noise per pair (median): real {np.median([p[2] for p in real_pairs]):.2f} cm, "
          f"simulated {np.median(noise_s):.2f} cm")
    print(f"  ranges received: real {100 * (1 - real_missed / real_rounds):.1f} % (from gaps in each pair's series), "
          f"simulated {100 * pub / upd:.1f} %")

    # Figure: three panels, as Figures 7 and 8 in docs/measurement_model.md.
    real_c, sim_c = "#1f4e79", "#e07b28"
    fig, ax = plt.subplots(1, 3, figsize=(16, 4.8))
    opti = [d for d in dists if d <= 16]
    ax[0].plot(opti, shape_real[:len(opti)], "o-", color=real_c, label="real (OptiTrack)")
    ax[0].plot(dists[len(opti):], shape_real[len(opti):], "o--", color=real_c, mfc="white",
               label="real (nominal distance, +-9 cm)")
    ax[0].plot(dists, shape_sim_all, "s-", color=sim_c, label="simulated")
    ax[0].set_xscale("log")
    ax[0].set_xticks([1, 2, 5, 10, 20, 50]); ax[0].set_xticklabels(["1", "2", "5", "10", "20", "50"])
    ax[0].set_title(f"Case I: error against distance (k = {k_real:+.2f} real, {k_sim:+.2f} sim, 1-16 m)")
    ax[0].set_xlabel("distance [m]"); ax[0].set_ylabel("median error, 1-16 m median removed [cm]")
    ax[0].legend(fontsize=8)

    xs = np.concatenate([p[0] for p in sim_points]); ys = np.concatenate([p[1] for p in sim_points])
    ax[1].plot(xs, ys, ".", color=sim_c, alpha=0.15, ms=3)
    ax[1].plot(lr, mr - mr.mean(), "o", color=real_c, ms=4)
    grid = np.linspace(lr.min(), lr.max(), 2)
    ax[1].plot(grid, k_r * (grid - lr.mean()), "-", color=real_c, label=f"real: k = {k_r:+.2f} cm/dB")
    ax[1].plot(grid, np.median(k_s) * (grid - lr.mean()), "-", color=sim_c,
               label=f"simulated: k = {np.median(k_s):+.2f} cm/dB")
    ax[1].set_title(f"Case III: pair medians (spread {np.std(mr - (k_r * lr + b_r), ddof=2):.1f} real, "
                    f"{np.median(spread_s):.1f} sim cm)")
    ax[1].set_xlabel("L = 20 log10 d [dB]"); ax[1].set_ylabel("pair median error, mean removed [cm]")
    ax[1].legend(fontsize=8)

    ax[2].plot(dists, [real_noise[d] for d in dists], "o-", color=real_c, label="noise, real")
    ax[2].plot(dists, [sim_noise[d] for d in dists], "s-", color=sim_c, label="noise, simulated")
    ax[2].set_xscale("log")
    ax[2].set_xticks([1, 2, 5, 10, 20, 50]); ax[2].set_xticklabels(["1", "2", "5", "10", "20", "50"])
    ax[2].set_ylim(0, 14)
    ax[2].set_xlabel("distance [m]"); ax[2].set_ylabel("noise sd [cm]")
    twin = ax[2].twinx()
    twin.plot(dists, [100 * sim_recv[d] for d in dists], ":", color=sim_c, label="ranges received, simulated")
    twin.set_ylim(0, 105); twin.set_ylabel("ranges received, simulated [%]")
    ax[2].set_title("Case I: noise, and ranges received")
    h1, l1 = ax[2].get_legend_handles_labels(); h2, l2 = twin.get_legend_handles_labels()
    ax[2].legend(h1 + h2, l1 + l2, fontsize=8, loc="center left")
    fig.tight_layout()
    fig.savefig(FIGURE, dpi=150)
    print(f"\nFigure saved to {FIGURE}")


if __name__ == "__main__":
    main()
