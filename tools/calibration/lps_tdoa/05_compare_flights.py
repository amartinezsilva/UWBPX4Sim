#!/usr/bin/env python3
"""Step 5: UTIL's TDOA2 flights against their replay, with the protocol.

docs/validation.md, Method. A link is one ring pair (A, A+1 mod 8) of one
flight, over the span replayed (04_replay_flights.py); the 0.27 % of TDOA2
values from other pairs (an anchor's packet lost, the next one used) are
left out. As in every moving experiment, the metrics use 0.5 m segments
(here of the true TDOA, compare.segment_by_distance), each with d set to the
legs' distance ratio d_B / d_A (so 20 log10(d) = L_B - L_A), and the
spatial correlation uses each pair's whole flight. Speeds from the Vicon path.
Reception isn't measured (the log holds received values only).

- LOS: one experiment per constellation (1-3: trials 1-6; 4: trial 1, three
  trajectories); gross outliers 1 m or more.
- NLOS: constellation 4's trials 2 (one wooden box), 3 (one metal box) and
  4 (one metal and three wooden boxes), the obstacles where UTIL surveyed
  them (obstacles.py); gross outliers 3 m or more. NLOS block: per trial and
  pair, the shift of the median and the change of the noise's robust sd
  against trial 1 (the same three trajectories without obstacles), real
  against simulated.

Real-against-real reference: each flight's first half against its second
half. Mean offset: the real data's mean of the LOS links' medians minus the
simulated one, computed here and removed from the real errors. Resolution:
one DW1000 tick. In-sample: the line-of-sight undetected-path zones were fitted on UTIL's
flights (which ones wasn't recorded); the obstacles' materials on the static
tests, so the NLOS flights test them out of sample.

Figures: docs/images/lps_tdoa_flights_los.png and
lps_tdoa_flights_nlos.png. Runs inside the container.

Usage: python3 05_compare_flights.py [path/to/util/dataset]
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

import dataset

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import compare  # noqa: E402
import protocol as P  # noqa: E402

OUT = HERE / "build" / "replay_flights"
IMAGES = HERE.parents[2] / "docs" / "images"
RESOLUTION_CM = 100 * dataset.RESOLUTION_M
SEGMENT_M = 0.5
LOS_ENVS = ("const1", "const2", "const3", "const4")
NLOS_ENVS = {2: "wood", 3: "metal", 4: "metal+wood"}


def env_of(f) -> str:
    return f"const{f.constellation}" if f.constellation < 4 or f.trial == 1 else NLOS_ENVS[f.trial]


def pair_name(pair) -> str:
    return f"a{pair[0]}a{pair[1]}"


def legs(f, pair, t_abs):
    """The legs' distance ratio d_B / d_A at absolute times t_abs."""
    p = f.tag_at(t_abs)
    return np.linalg.norm(p - f.anchors[pair[1]], axis=1) / np.linalg.norm(p - f.anchors[pair[0]], axis=1)


def speed_at(f, t_abs):
    return np.interp(t_abs, f.speed[:, 0], f.speed[:, 1])


def real_links(flights, spans):
    out = {}
    for f in flights:
        start, end = spans[f.name]
        for pair, rows in f.tdoa.items():
            if pair[1] != (pair[0] + 1) % 8:
                continue
            sel = (rows[:, 0] >= start) & (rows[:, 0] <= end)
            t = rows[sel, 0]
            truth = f.truth_m(pair, t)
            out[(env_of(f), f.name, pair_name(pair))] = {
                "err": 100 * (rows[sel, 1] - truth), "truth_m": truth, "d_of_range": legs(f, pair, t),
                "t_s": t - start, "speed": speed_at(f, t), "k": int(sel.sum()), "n": 0}
    return out


def sim_links(flights, spans):
    by_name = {f.name: f for f in flights}
    raw, _ = compare.load_sim(OUT / "sim.txt")
    out = {}
    for (const, rest, pair, rep), link in raw.items():
        f = by_name[f"{const}-{rest}"]
        a, b = (int(x) for x in pair[1:].split("a"))
        t_abs = link["t_s"] + spans[f.name][0]
        out[(env_of(f), f.name, pair, rep)] = {**link, "d_of_range": legs(f, (a, b), t_abs),
                                               "speed": speed_at(f, t_abs), "n": 0}
    return out


def halves(links):
    a, b = {}, {}
    for k, v in links.items():
        h = len(v["err"]) // 2
        for target, sl in ((a, slice(0, h)), (b, slice(h, None))):
            target[k] = {**v, **{f: np.asarray(v[f])[sl] for f in ("err", "truth_m", "d_of_range", "t_s", "speed")},
                         "k": len(v["err"][sl])}
    return compare.segment_by_distance(a, SEGMENT_M), compare.segment_by_distance(b, SEGMENT_M)


def nlos_block(real, sim) -> None:
    """Per trial and pair, against trial 1's same trajectories."""
    reps = sorted({k[3] for k in sim})

    def summary(links):
        prep = P.prepare(links, P.GROSS_FAR_CM)
        if not prep:
            return float("nan"), float("nan")
        med = float(np.median(np.concatenate([p["kept"] for p in prep])))
        return med, P.statistics(prep, dither_cm=RESOLUTION_CM)["noise robust sd"]

    def pick(links, trial, pair, rep=None):
        return [v for k, v in links.items() if f"-trial{trial}-" in k[1] and k[1].startswith("const4")
                and k[2] == pair and (rep is None or k[3] == rep)]

    print("\nNLOS block: per pair, against trial 1 (same trajectories, no obstacles); "
          "real / simulated median [5-95 %] over replicates (cm)")
    print(f"  {'trial':<11} {'pair':<5} {'shift real':>10} {'shift sim':>24} {'sd change real':>15} {'sd change sim':>24}")
    for trial, env in NLOS_ENVS.items():
        for a in range(8):
            pair = pair_name((a, (a + 1) % 8))
            base_r, r = summary(pick(real, 1, pair)), summary(pick(real, trial, pair))
            shift_s, sd_s = [], []
            for rep in reps:
                b, s = summary(pick(sim, 1, pair, rep)), summary(pick(sim, trial, pair, rep))
                shift_s.append(s[0] - b[0]); sd_s.append(s[1] - b[1])
            m, lo, hi = P.summarise(shift_s); m2, lo2, hi2 = P.summarise(sd_s)
            print(f"  {env:<11} {pair:<5} {r[0] - base_r[0]:>+10.1f} {m:>+9.1f} [{lo:+.1f}, {hi:+.1f}]"
                  f" {r[1] - base_r[1]:>+15.1f} {m2:>+9.1f} [{lo2:+.1f}, {hi2:+.1f}]")


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ROOT
    spans = {}
    for line in open(OUT / "spans.txt"):
        name, start, end = line.split()
        spans[name] = (float(start), float(end))
    flights = [dataset.load_flight(name, root) for name in spans]
    real, sim = real_links(flights, spans), sim_links(flights, spans)

    los_r = [np.median(v["err"]) for k, v in real.items() if k[0] in LOS_ENVS]
    los_s = [np.median(v["err"]) for k, v in sim.items() if k[0] in LOS_ENVS]
    offset = float(np.mean(los_r) - np.mean(los_s))
    print(f"Mean offset removed from the real errors: {offset:+.2f} cm "
          f"(real LOS link medians {np.mean(los_r):+.2f}, simulated {np.mean(los_s):+.2f})")
    for v in real.values():
        v["err"] = v["err"] - offset

    seg_r, seg_s = compare.segment_by_distance(real, SEGMENT_M), compare.segment_by_distance(sim, SEGMENT_M)
    for v in seg_s.values():      # real reception isn't measured, and d isn't a distance here
        v["n"] = 0
    ref_a, ref_b = halves(real)

    def part(links, envs):
        return {k: v for k, v in links.items() if k[0] in envs}

    def reference(envs):
        ref = {e: (list(part(ref_a, (e,)).values()), list(part(ref_b, (e,)).values())) for e in envs}
        ref["all"] = (list(part(ref_a, envs).values()), list(part(ref_b, envs).values()))
        return ref

    print("\n=== LOS flights, per constellation ===")
    compare.evaluate(part(seg_r, LOS_ENVS), {}, part(seg_s, LOS_ENVS), {},
                     IMAGES / "lps_tdoa_flights_los.png", envs=LOS_ENVS, resolution_cm=RESOLUTION_CM,
                     reference=reference(LOS_ENVS), time_links=(part(real, LOS_ENVS), part(sim, LOS_ENVS)),
                     quantity="TDOA")
    envs = tuple(NLOS_ENVS.values())
    print("\n=== NLOS flights (constellation 4), gross outliers 3 m or more ===")
    compare.evaluate(part(seg_r, envs), {}, part(seg_s, envs), {},
                     IMAGES / "lps_tdoa_flights_nlos.png", envs=envs, resolution_cm=RESOLUTION_CM,
                     reference=reference(envs), time_links=(part(real, envs), part(sim, envs)),
                     exclude_cm=P.GROSS_FAR_CM, quantity="TDOA")
    nlos_block(real, sim)


if __name__ == "__main__":
    main()
