#!/usr/bin/env python3
"""Step 3: the Eliko run against a preset's replay (02_replay.py), the standard comparison.

Real links: per tag and anchor, error = range - true distance (dataset.py),
within the replayed span. Two environments:
- "ground": the run's first part, UAV on the ground (height above take-off
  below 01_check.FLYING_M) while the UGV drives, before the first driver gap
  (GROUND_END_S after the replay's start). The main target: the ground
  truth is DLL LiDAR localisation, which errs less with the UAV still.
- "flight": the UAV flying. A secondary check, limited by the ground truth:
  01_check.py found an error shared by every pair at once (5 s medians move
  +-20 cm), the robots' relative position error. Also evaluated as
  "flight-shared", with that shared error removed: from each range, the
  median over all pairs (each pair's median removed) within
  +-SHARED_WINDOW_S, real and simulated alike.
In each environment the real data's mean offset (the mean of its links'
medians) is removed, since every preset centres offsets on zero; both are
printed. Split into 0.5 m segments of true distance
(compare.segment_by_distance); the spatial correlation uses each link's whole
time series. Attempts aren't logged (the driver's gaps aren't the radio's
dropouts), so packet reception reads "not measured".

Simulated ranges are sampled at the real ones' times: for each real range,
the first simulated range of the same link and replicate at or after it.
Real-against-real reference: each real link's first half in time against
its second half. Speed per range: the anchor's and tag's relative speed.
Figures: build/replay_<preset>/eliko.png. Runs inside the container.

Usage: python3 03_compare.py PRESET
"""

from __future__ import annotations

import sys
from importlib import import_module
from pathlib import Path

import numpy as np

import dataset

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import compare  # noqa: E402

rp = import_module("02_replay")
chk = import_module("01_check")
SEGMENT_M = 0.5
GROUND_END_S = 55.0
SHARED_WINDOW_S = 2.5
ENVS = ("ground", "flight")


def relative_speed(run, a, g, t):
    v = lambda node: (run.position_of(node, t + 0.25) - run.position_of(node, t - 0.25)) / 0.5  # noqa: E731
    return np.linalg.norm(v(g) - v(a), axis=1)


def load_sim_at(sim_path, real):
    """Simulated links {(env, tag, anchor id, rep): link}, one range per real range."""
    times = {}
    for (env, tag, aid), link in real.items():
        times.setdefault((tag, aid), []).append((link["t_s"], env))
    sorted_times = {}
    for key, parts in times.items():
        t = np.concatenate([p[0] for p in parts])
        env = np.concatenate([np.full(len(p[0]), p[1]) for p in parts])
        o = np.argsort(t)
        sorted_times[key] = (t[o], env[o])
    state = {}
    for line in open(sim_path):
        if not line.startswith("M "):
            continue
        _, label, aid, t, truth, rng = line.split()
        tag, rep = label.split("|")
        key = (tag, int(aid))
        if key not in sorted_times:
            continue
        T, E = sorted_times[key]
        st = state.setdefault(key + (int(rep),), [0, []])
        t = float(t)
        j = st[0]
        if j < len(T) and t >= T[j]:
            st[1].append((E[j], t, float(truth), float(rng) - float(truth)))
            while j < len(T) and T[j] <= t:
                j += 1
            st[0] = j
    sim = {}
    for (tag, aid, rep), (_, rows) in state.items():
        for env in ENVS:
            r = [x[1:] for x in rows if x[0] == env]
            if not r:
                continue
            t, truth, err = (np.array(c) for c in zip(*r))
            sim[(env, tag, aid, rep)] = {"t_s": t, "truth_m": truth / 100, "err": err, "k": len(t), "n": 0,
                                         "d": float(np.median(truth / 100))}
    return sim


def remove_shared(links, env, new_env):
    """Links of env, keyed (env, tag, anchor[, rep]), with the error shared by
    all pairs (see the docstring) removed; keyed new_env."""
    out = {}
    for rep in sorted({k[3] if len(k) > 3 else None for k in links if k[0] == env}, key=str):
        keys = [k for k in links if k[0] == env and (k[3] if len(k) > 3 else None) == rep]
        t = np.concatenate([links[k]["t_s"] for k in keys])
        e = np.concatenate([links[k]["err"] - np.median(links[k]["err"]) for k in keys])
        o = np.argsort(t)
        t, e = t[o], e[o]
        for k in keys:
            tk = links[k]["t_s"]
            lo, hi = np.searchsorted(t, tk - SHARED_WINDOW_S), np.searchsorted(t, tk + SHARED_WINDOW_S)
            shared = np.array([np.median(e[a:b]) for a, b in zip(lo, hi)])
            out[(new_env,) + k[1:]] = {**links[k], "err": links[k]["err"] - shared}
    return out


def subset(link, mask):
    out = dict(link)
    for k in ("err", "truth_m", "t_s", "speed"):
        if k in link:
            out[k] = np.asarray(link[k])[mask]
    out["k"] = int(mask.sum())
    out["d"] = float(np.median(out["truth_m"])) if mask.any() else None
    return out


def main() -> None:
    preset = sys.argv[1]
    out = HERE / "build" / f"replay_{preset}"
    start = float((out / "starts.txt").read_text())
    run = dataset.load()
    end = min(run.ugv[-1, 0], run.uav[-1, 0])
    height = np.interp(run.t, run.height[:, 0], run.height[:, 1])
    inside = (run.t >= start) & (run.t <= end)
    env_of = np.where(height > chk.FLYING_M, "flight",
                      np.where(run.t - start < GROUND_END_S, "ground", ""))
    truth = run.true_range_cm()
    real = {}
    for g in sorted(dataset.TAGS):
        for a, aid in rp.ANCHOR_IDS.items():
            for env in ENVS:
                k = inside & (env_of == env) & (run.anchor == a) & (run.tag == g)
                if k.sum() < 10:
                    continue
                t = run.t[k]
                real[(env, g, aid)] = {"t_s": t - start, "truth_m": truth[k] / 100,
                                       "err": run.range_cm[k] - truth[k], "speed": relative_speed(run, a, g, t),
                                       "k": int(k.sum()), "n": 0, "d": float(np.median(truth[k] / 100))}
    for env in ENVS:
        medians = [np.median(v["err"]) for k, v in real.items() if k[0] == env]
        mean_cm = float(np.mean(medians))
        print(f"{env}: mean offset removed {mean_cm:+.2f} cm (mean of {len(medians)} links' medians; "
              f"their sd {np.std(medians, ddof=1):.1f} cm)")
        for k in [k for k in real if k[0] == env]:
            real[k]["err"] = real[k]["err"] - mean_cm

    sim = load_sim_at(out / "sim.txt", real)
    for (env, g, aid, rep), link in sim.items():
        a = next(s for s, i in rp.ANCHOR_IDS.items() if i == aid)
        link["speed"] = relative_speed(run, a, g, link["t_s"] + start)
    real.update(remove_shared(real, "flight", "flight-shared"))
    sim.update(remove_shared(sim, "flight", "flight-shared"))

    reference = {}
    for env in ENVS + ("flight-shared",):
        halves = ([], [])
        for key, link in real.items():
            if key[0] != env:
                continue
            mid = np.median(link["t_s"])
            for i, m in enumerate((link["t_s"] < mid, link["t_s"] >= mid)):
                halves[i].append(subset(link, m))
        reference[env] = tuple(list(compare.segment_by_distance(
            {("half", str(j), 0): l for j, l in enumerate(h)}, SEGMENT_M).values()) for h in halves)

    real_s, sim_s = compare.segment_by_distance(real, SEGMENT_M), compare.segment_by_distance(sim, SEGMENT_M)
    pick = lambda d, envs: {k: v for k, v in d.items() if k[0] in envs}  # noqa: E731
    print("\n=== ground (main target) and flight ===\n")
    compare.evaluate(pick(real_s, ENVS), {}, pick(sim_s, ENVS), {}, out / "eliko.png", envs=ENVS,
                     reference=reference, time_links=(pick(real, ENVS), pick(sim, ENVS)), bin_min_links=3)
    print("\n=== flight-shared: flight with the error shared by all pairs removed ===\n")
    only = ("flight-shared",)
    compare.evaluate(pick(real_s, only), {}, pick(sim_s, only), {}, out / "eliko_flight_shared.png", envs=only,
                     reference=reference, time_links=(pick(real, only), pick(sim, only)), bin_min_links=3)


if __name__ == "__main__":
    main()
