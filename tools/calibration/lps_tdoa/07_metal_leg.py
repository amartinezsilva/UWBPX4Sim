#!/usr/bin/env python3
"""Step 7: the metal-blocked leg in UTIL's flights, real against simulated.

A diagnostic, not a fit. In constellation 4's trials 3 and 4 the metal box
stands in front of anchor 2, so pairs a1a2 (d_2 - d_1) and a2a3 (d_3 - d_2)
carry its leg. The leg's excess is each pair's error, signed so the blocked
leg reads long, minus the pair's median in trial 1 on the same trajectory
(no obstacles). Only samples whose tag-anchor 2 line crosses the box
(obstacles.crosses) count as blocked.

Reported:
- the distribution of the excess, real and simulated (all replicates);
- runs: how many consecutive blocked samples stay beyond 1 m;
- repeatability: per 0.25 m cell of tag position, the median and the share
  beyond 1 m, correlated between flights that share cells;
- by shadow depth (obstacles.edge_detour_cm): the share beyond 1 m, and the
  medians of the core (< 80 cm) and of the jumps (> 80 cm);
- by tag speed.

Uses steps 4's replay (build/replay_flights). Output on stdout. Runs inside
the container.

Usage: python3 07_metal_leg.py [path/to/util/dataset]
"""

from __future__ import annotations

import importlib
import sys
from pathlib import Path

import numpy as np

import dataset
import obstacles

flights_cmp = importlib.import_module("05_compare_flights")

ANCHOR = 2
TRIALS = (3, 4)
SIGN = {"a1a2": +1, "a2a3": -1}       # makes anchor 2's leg read long
JUMP_CM = 100.0
CORE_MAX_CM = 80.0
CELL_M = 0.25


def leg_excess(links, flights, spans, trial, rep=None):
    """{(flight, pair): excess, t, blocked, position, speed} for anchor 2's pairs."""
    out = {}
    for k, v in links.items():
        name, pair = k[1], k[2]
        if (not name.startswith("const4") or f"-trial{trial}-" not in name or pair not in SIGN
                or (rep is not None and k[3] != rep)):
            continue
        ref_name = "const4-trial1-tdoa2-" + name.split("-")[-1]
        ref = [w["err"] for kk, w in links.items() if kk[1] == ref_name and kk[2] == pair
               and (rep is None or kk[3] == rep)]
        f = flights[name]
        t_abs = np.asarray(v["t_s"]) + spans[name][0]
        pos = f.tag_at(t_abs)
        blocked = np.zeros(len(pos), bool)
        for box in obstacles.trial_boxes(trial):
            if box.material == "metal":
                blocked |= obstacles.crosses(box, pos, f.anchors[ANCHOR])
        out[(name, pair)] = {"x": SIGN[pair] * (np.asarray(v["err"]) - np.median(np.concatenate(ref))),
                             "t": t_abs, "blk": blocked, "pos": pos, "speed": np.asarray(v["speed"])}
    return out


def pooled(d, field, blocked=True):
    return np.concatenate([v[field][v["blk"] == blocked] for v in d.values()])


def distribution(label, d, blocked=True):
    x = pooled(d, "x", blocked)
    if not len(x):
        return
    edges = [-1e5, 0, 60, 100, 150, 200, 1e5]
    share = 100 * np.histogram(x, edges)[0] / len(x)
    q = np.percentile(x, [5, 50, 95])
    print(f"  {label:<30} n {len(x):>6}  " + " ".join(f"{s:6.1f}" for s in share)
          + f"   q5/50/95 {q[0]:+5.0f} {q[1]:+5.0f} {q[2]:+5.0f}")


def runs(d):
    lengths = []
    for v in d.values():
        n = 0
        for big in (v["x"] > JUMP_CM) & v["blk"]:
            if big:
                n += 1
            elif n:
                lengths.append(n)
                n = 0
        if n:
            lengths.append(n)
    lengths = np.array(lengths)
    if not len(lengths):
        return "none"
    return (f"{len(lengths)} runs, single samples {100 * np.mean(lengths == 1):.0f} %, longest {lengths.max()},"
            f" jump samples in runs of 5 or more {100 * lengths[lengths >= 5].sum() / lengths.sum():.0f} %")


def repeatability(d):
    """Correlations (cell median, cell jump share) between every two flights sharing >= 8 cells."""
    cells = {}
    for (name, pair), v in d.items():
        m = v["blk"]
        keys = np.floor(v["pos"][m, :2] / CELL_M).astype(int)
        x = v["x"][m]
        for key in {tuple(c) for c in keys}:
            sel = np.all(keys == key, axis=1)
            if sel.sum() >= 5:
                cells.setdefault((pair, key), {})[name] = (np.median(x[sel]), np.mean(x[sel] > JUMP_CM))
    names = sorted({n for c in cells.values() for n in c})
    med, share = [], []
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            s = np.array([(c[a], c[b]) for c in cells.values() if a in c and b in c])
            if len(s) >= 8:
                med.append(np.corrcoef(s[:, 0, 0], s[:, 1, 0])[0, 1])
                if s[:, 0, 1].std() > 0 and s[:, 1, 1].std() > 0:
                    share.append(np.corrcoef(s[:, 0, 1], s[:, 1, 1])[0, 1])
    fmt = lambda r: f"{np.min(r):+.2f} / {np.median(r):+.2f} / {np.max(r):+.2f}" if r else "n/a"  # noqa: E731
    return f"{len(med)} flight pairs; cell median {fmt(med)}; jump share {fmt(share)} (min / median / max)"


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ROOT
    spans = {}
    for line in open(flights_cmp.OUT / "spans.txt"):
        name, start, end = line.split()
        spans[name] = (float(start), float(end))
    flights = {n: dataset.load_flight(n, root) for n in spans}
    real = flights_cmp.real_links(list(flights.values()), spans)
    sim = flights_cmp.sim_links(list(flights.values()), spans)
    reps = sorted({k[3] for k in sim})

    r = {t: leg_excess(real, flights, spans, t) for t in TRIALS}
    s = {t: {(k, rep): v for rep in reps for k, v in leg_excess(sim, flights, spans, t, rep).items()} for t in TRIALS}
    s0 = {t: leg_excess(sim, flights, spans, t, reps[0]) for t in TRIALS}
    r1 = leg_excess(real, flights, spans, 1)

    print(f"Anchor {ANCHOR}'s leg excess (cm, blocked leg long) against trial 1, same trajectory")
    print("Blocked share per flight and pair: " + ", ".join(
        f"{k[0].split('-')[1]}-{k[0].split('-')[-1]} {k[1]} {100 * v['blk'].mean():.0f} %"
        for t in TRIALS for k, v in r[t].items()))
    print("\nDistribution: share (%) in < 0 / 0-60 / 60-100 / 100-150 / 150-200 / > 200 cm")
    distribution("real trial 1 (no obstacle)", r1, False)
    for t in TRIALS:
        distribution(f"real trial {t}, blocked", r[t])
        distribution(f"real trial {t}, not blocked", r[t], False)
        distribution(f"sim trial {t}, blocked ({len(reps)} reps)", s[t])
    print(f"\nRuns of blocked samples beyond {JUMP_CM:.0f} cm")
    for t in TRIALS:
        print(f"  real trial {t}: {runs(r[t])}")
        print(f"  sim trial {t}, replicate {reps[0]}: {runs(s0[t])}")
    print(f"\nRepeatability over shared {CELL_M} m cells (blocked samples)")
    print(f"  real, trials {TRIALS}: {repeatability({k: v for t in TRIALS for k, v in r[t].items()})}")
    print(f"  sim, replicate {reps[0]}: {repeatability({k: v for t in TRIALS for k, v in s0[t].items()})}")

    x, g, sp = [], [], []
    for t in TRIALS:
        box = next(b for b in obstacles.trial_boxes(t) if b.material == "metal")
        for (name, pair), v in r[t].items():
            m = v["blk"]
            x.append(v["x"][m]); sp.append(v["speed"][m])
            g.append(obstacles.edge_detour_cm(box, v["pos"][m], flights[name].anchors[ANCHOR]))
    x, g, sp = np.concatenate(x), np.concatenate(g), np.concatenate(sp)
    core, jump = x < CORE_MAX_CM, x > CORE_MAX_CM
    print("\nReal blocked samples by shadow depth (edge detour, cm)")
    for lo, hi in ((0, 2), (2, 5), (5, 10), (10, 20), (20, 100)):
        m = (g >= lo) & (g < hi)
        if m.sum():
            print(f"  {lo:>3}-{hi:<3} n {m.sum():>6}  beyond {JUMP_CM:.0f} cm {100 * np.mean(x[m] > JUMP_CM):5.1f} %"
                  f"  core median {np.median(x[m & core]):+4.0f}"
                  f"  jump median {np.median(x[m & jump]) if (m & jump).any() else float('nan'):+4.0f}")
    print("  core q5/25/50/75/95: " + " ".join(f"{v:+.0f}" for v in np.percentile(x[core], [5, 25, 50, 75, 95])))
    print("  jump q5/25/50/75/95: " + " ".join(f"{v:+.0f}" for v in np.percentile(x[jump], [5, 25, 50, 75, 95])))
    print(f"  core vs detour, Pearson {np.corrcoef(g[core], x[core])[0, 1]:.2f}")
    print("\nReal blocked samples by tag speed")
    for lo, hi in ((0, 0.2), (0.2, 0.5), (0.5, 1.0), (1.0, 9.0)):
        m = (sp >= lo) & (sp < hi)
        if m.sum():
            print(f"  {lo:.1f}-{hi:.1f} m/s  n {m.sum():>6}  beyond {JUMP_CM:.0f} cm {100 * np.mean(x[m] > JUMP_CM):5.1f} %"
                  f"  median {np.median(x[m]):+.0f}")


if __name__ == "__main__":
    main()
