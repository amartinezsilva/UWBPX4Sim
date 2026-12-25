#!/usr/bin/env python3
"""Step 5: MILUV's flights against a preset's replay (04_replay.py), the standard comparison.

Real links: per experiment, tag and anchor, the tag-anchor ranges while the
tag flies (above 04_replay.FLYING_Z_M) within its replayed span; error =
range_raw - gt_range, with the real data's mean offset removed, since every
preset centres offsets on zero: the mean of the links' median errors over
their clear samples (below), where the carrier shadow doesn't reach, so the
offset is the antenna delays' alone. Split into 0.5 m segments of true distance
(compare.segment_by_distance); the spatial correlation uses each link's whole
time series. Attempts aren't logged, so packet reception reads "not
measured".

Environments: "one", "three", "obstacles" (04_replay.py), and separately "clear": every
flight's ranges with the tag's own drone behind it (cos below -0.5 at the
tag between the anchor and the drone's centre, 01_check.py), real and
simulated alike (the simulated ranges follow the same paths), to separate
the drone-side effect, which no preset models, from the rest.

Simulated ranges are sampled at the real ones' times: for each real range,
the first simulated range of the same link and replicate at or after its
time (at most one update later: 33 ms at 30 Hz). The presets publish at 10-
30 Hz and MILUV at 1.2-6 Hz per pair, so without this the short-term noise,
spatial correlation and tails moving/still would compare different sampling; it also
keeps memory to the real data's size (sim.txt is streamed).

Real-against-real reference: each real link's first half in time against
its second half.

Two evaluations, so that "all" pools each range once: the three
environments, and "clear" alone. Then the carrier shadow's targets
(shadow_tables): on the main environments' links, the long share (more
than 30 cm over the link's clear median, real and per simulated replicate)
where the line crosses the carrier box (04_replay.crosses_carrier), by
distance and by elevation in the body frame, and where it doesn't, with the
drone in front of the tag or behind it. Figures: build/replay_<preset>/flights.png
and flights_clear.png. Runs inside the container.

Usage: python3 05_compare.py PRESET [miluv_root]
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

rp = import_module("04_replay")
chk = import_module("01_check")
cs = import_module("06_carrier_shadow")
SEGMENT_M = 0.5
ENVS = ("one", "three", "obstacles")
CLEAR_COS = -0.5


def geometry(exp, tag, anchor, t):
    """Speed (m/s) and cos of the drone-side angle, at Vicon times t."""
    p = exp.position_of(tag, t)
    speed = np.linalg.norm(exp.position_of(tag, t + 0.05) - exp.position_of(tag, t - 0.05), axis=1) / 0.1
    u = np.asarray(exp.anchors[anchor], float) - p
    v = exp.pose_at(exp.robot_of(tag), t)[0] - p
    cos = np.sum(u * v, 1) / np.linalg.norm(u, axis=1) / np.linalg.norm(v, axis=1)
    return speed, cos


def load_sim_at(sim_path, real):
    """Simulated links {(env, point, anchor, rep): link}, one range per real range (see the docstring)."""
    times = {(k[0], k[1], k[2]): np.sort(v["t_s"]) for k, v in real.items()}
    state = {}
    for line in open(sim_path):
        if not line.startswith("M "):
            continue
        _, label, anchor, t, truth, rng = line.split()
        position, rep = label.split("|")
        env, point = position.split("-", 1)
        key = (env, point, int(anchor))
        T = times.get(key)
        if T is None:
            continue
        st = state.setdefault(key + (int(rep),), [0, [], [], []])
        t = float(t)
        j = st[0]
        if j < len(T) and t >= T[j]:
            st[1].append(t)
            st[2].append(float(truth))
            st[3].append(float(rng) - float(truth))
            while j < len(T) and T[j] <= t:
                j += 1
            st[0] = j
    sim = {}
    for key, (_, t, truth, err) in state.items():
        truth = np.array(truth) / 100
        sim[key] = {"t_s": np.array(t), "truth_m": truth, "err": np.array(err), "k": len(t), "n": 0,
                    "d": float(np.median(truth))}
    return sim


def subset(link, mask):
    out = dict(link)
    for k in ("err", "truth_m", "t_s", "speed"):
        out[k] = np.asarray(link[k])[mask]
    out["k"] = int(mask.sum())
    out["n"] = 0                      # a subset's attempts aren't known
    out.pop("dropped_m", None)
    out["d"] = float(np.median(out["truth_m"])) if mask.any() else None
    return out


def main() -> None:
    preset = sys.argv[1]
    root = Path(sys.argv[2]) if len(sys.argv) > 2 else dataset.DEFAULT_DIR
    out = HERE / "build" / f"replay_{preset}"
    starts = {(n, int(g)): float(s) for n, g, s in (l.split() for l in open(out / "starts.txt"))}
    exps = {}
    real, cos_real = {}, {}
    for env, name in rp.flights(root):
        exp = exps[name] = dataset.load(name, root)
        c = lambda k: dataset.column(exp, k)
        t, fr, to = c("timestamp"), c("from_id"), c("to_id")
        raw, gt = c("range_raw"), c("gt_range")
        for g in rp.tag_ids(exp):
            span = rp.tag_track(exp, g)[[0, -1], 0]
            for a in exp.anchors:
                k = (((fr == g) & (to == a)) | ((fr == a) & (to == g))) & (t >= span[0]) & (t <= span[1])
                if k.any():
                    k[k] = exp.position_of(g, t[k])[:, 2] > rp.FLYING_Z_M
                if k.sum() < 10:
                    continue
                speed, cos = geometry(exp, g, a, t[k])
                key = (env, f"{name}.t{g}", a)
                real[key] = {"truth_m": gt[k], "t_s": t[k] - starts[(name, g)], "speed": speed,
                             "err": 100 * (raw[k] - gt[k]), "k": int(k.sum()), "n": 0, "d": float(np.median(gt[k]))}
                cos_real[key] = cos
    clear_medians = [np.median(l["err"][cos_real[k] < CLEAR_COS]) for k, l in real.items()
                     if np.sum(cos_real[k] < CLEAR_COS) >= 10]
    mean_cm = float(np.mean(clear_medians))
    print(f"Mean offset removed from the real errors: {mean_cm:+.2f} cm "
          f"(mean of {len(clear_medians)} links' medians over their clear samples)\n")
    for l in real.values():
        l["err"] = l["err"] - mean_cm

    sim = load_sim_at(out / "sim.txt", real)
    cos_sim = {}
    for key, link in sim.items():
        name, g = key[1].rsplit(".t", 1)
        exp, g = exps[name], int(g)
        link["speed"], cos_sim[key] = geometry(exp, g, key[2], link["t_s"] + starts[(name, g)])

    # "clear": every flight's ranges with the drone behind the tag
    for links, coss in ((real, cos_real), (sim, cos_sim)):
        for key in [k for k in links if k[0] != "clear"]:
            m = coss[key] < CLEAR_COS
            if m.sum() >= 10:
                links[("clear",) + key[1:]] = subset(links[key], m)

    halves = ([], [])
    for key, link in real.items():
        if key[0] == "clear":
            continue
        mid = np.median(link["t_s"])
        for i, m in enumerate((link["t_s"] < mid, link["t_s"] >= mid)):
            halves[i].append(subset(link, m))
    halves = tuple(list(compare.segment_by_distance({("half", str(i), 0): l for i, l in enumerate(h)},
                                                    SEGMENT_M).values()) for h in halves)

    real_s, sim_s = compare.segment_by_distance(real, SEGMENT_M), compare.segment_by_distance(sim, SEGMENT_M)
    main_ = lambda d: {k: v for k, v in d.items() if k[0] != "clear"}
    only_clear = lambda d: {k: v for k, v in d.items() if k[0] == "clear"}
    print("=== Every flight (one, three, obstacles; all = their pool) ===\n")
    compare.evaluate(main_(real_s), {}, main_(sim_s), {}, out / "flights.png", envs=ENVS,
                     reference={"all": halves}, time_links=(main_(real), main_(sim)))
    print("\n=== clear: the drone behind the tag, every flight ===\n")
    compare.evaluate(only_clear(real_s), {}, only_clear(sim_s), {}, out / "flights_clear.png", envs=("clear",),
                     time_links=(only_clear(real), only_clear(sim)))
    shadow_tables(main_(real), main_(sim), exps, starts)


LONG_CM = 30.0
D_BINS = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 9.0)
E_BINS = (-90, -15, -5, 5, 15, 30, 90)


def shadow_geometry(links, exps, starts):
    """Per link: (long, crossing, drone in front, distance m, elevation deg), flying samples."""
    out = {}
    for key, link in links.items():
        name, g = key[1].rsplit(".t", 1)
        exp, g = exps[name], int(g)
        t = link["t_s"] + starts[(name, g)]
        anchor = np.tile(np.asarray(exp.anchors[key[2]], float), (len(t), 1))
        s, _, elev, _ = cs.side(exp, g, anchor, t)
        clear = s < 0
        if clear.sum() < 10:
            continue
        e = link["err"] - np.median(link["err"][clear])
        out[key] = (e > LONG_CM, rp.crosses_carrier(exp, g, anchor, t), s > 0, link["truth_m"], elev)
    return out


def shadow_tables(real, sim, exps, starts):
    r, s = shadow_geometry(real, exps, starts), shadow_geometry(sim, exps, starts)
    pool = lambda g, keys: [np.concatenate([g[k][i] for k in keys]) for i in range(5)]
    R = pool(r, r.keys())
    reps = sorted({k[3] for k in s})
    S = [pool(s, [k for k in s if k[3] == rep]) for rep in reps]

    def row(label, select):
        k = select(R)
        sims = [np.mean(x[0][select(x)]) * 100 for x in S if select(x).sum() > 0]
        if k.sum() < 100 or not sims:
            return
        lo, med, hi = np.percentile(sims, [5, 50, 95])
        print(f"  {label:<34} n {k.sum():7d}   real {np.mean(R[0][k]) * 100:5.1f} %   "
              f"sim {med:5.1f} [{lo:.1f}, {hi:.1f}] %")

    print(f"\n=== Carrier shadow: long share (> {LONG_CM:.0f} cm over the link's clear median), "
          f"flying, every flight ===\n")
    print(f"Line crossing the carrier box {rp.CARRIER_SIZE_M} m, by distance:")
    for lo, hi in zip(D_BINS[:-1], D_BINS[1:]):
        row(f"{lo:.0f}-{hi:.0f} m (L_d {20 * np.log10(max(lo, 1)):.1f}-{20 * np.log10(hi):.1f} dB)",
            lambda x: x[1] & (x[3] >= lo) & (x[3] < hi))
    print("Line crossing the carrier box, by elevation in the body frame:")
    for lo, hi in zip(E_BINS[:-1], E_BINS[1:]):
        row(f"{lo:+d} to {hi:+d} deg", lambda x: x[1] & (x[4] >= lo) & (x[4] < hi))
    print("Not crossing:")
    row("drone in front of the tag", lambda x: ~x[1] & x[2])
    row("drone behind the tag", lambda x: ~x[1] & ~x[2])
    row("all flying", lambda x: np.ones(len(x[0]), bool))


if __name__ == "__main__":
    main()
