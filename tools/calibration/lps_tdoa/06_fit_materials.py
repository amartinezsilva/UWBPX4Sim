#!/usr/bin/env python3
"""Step 6: fit the wooden-furniture rate and the metal detour loss.

Obstacles stay solid boxes: on UTIL's static tests they follow the
placements better than the objects' real construction (an empirical
result, not a physical one).
Two values are fitted, each on its own obstacles, by the NLOS block's shift
(median against the obstacle-free reference, as in steps 3 and 5):

- WOOD_FRACTIONS: the rate of wooden furniture, as a fraction F of ITU-R
  P.2040's wood rate, swept as a custom material ("furniture_fit", same eps_r).
  Fitted on the static wooden shelf and wooden cabinet, and flight trial 2
  (one wooden box: pairs a1a2 and a2a3).
- METAL_DETOURS_DB: material_metal_detour_loss_db. Fitted on the static
  metal tests and flight trial 3 (one metal box: pairs a1a2 and a2a3).

Each fitting point (an obstacle kind, or a blocked flight pair) counts
equally; the best value minimises the summed squared shift error. Trial 4
(metal and three wooden boxes) isn't used: it's the held-out check, run by
steps 2-5 once the preset has the fitted values.

Outcome: rejected. The best values (F = 0.6, 18 dB) improve the shifts,
held-out trial 4 included, but worsen W1 in most NLOS groups (static shelf
2.4 -> 8.5 cm, static metal 3.7 -> 6.8, trial 4 10.7 -> 15.7), so the preset
keeps wood and 20 dB. This script reports shifts only, not W1.

The references (static los-data, flight trial 1) don't depend on either
value, so they're replayed once. REPLICATES replicates, offsets and seeds
from a fixed master seed. Output in build/fit_materials/ (gitignored).
Runs inside the container.

Usage: python3 06_fit_materials.py [path/to/util/dataset]
"""

from __future__ import annotations

import importlib
import math
import os
import random
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import yaml

import dataset
import obstacles

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import compare  # noqa: E402
import protocol as P  # noqa: E402
import replay  # noqa: E402

static_cmp = importlib.import_module("03_compare_static")
flights_rep = importlib.import_module("04_replay_flights")
flights_cmp = importlib.import_module("05_compare_flights")

PRESET = "lps_tdoa"
OUT = HERE / "build" / "fit_materials"
REPLICATES = 10
MASTER_SEED = 20261224
WOOD_FRACTIONS = [round(0.1 * k, 1) for k in range(2, 11)]
METAL_DETOURS_DB = [8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0]
WOOD_STATIC = ("wooden-shelf", "wooden-cabinet")
WOOD_TRIAL, METAL_TRIAL = 2, 3
BLOCKED_PAIRS = ("a1a2", "a2a3")
RESOLUTION_CM = 100 * dataset.RESOLUTION_M
WOOD_EPS_R = 1.99
WOOD_RATE_DB_PER_M = 1636 * 0.0047 * 4.0 ** 1.0718 / math.sqrt(WOOD_EPS_R)   # ITU-R P.2040 wood, 4 GHz


def loss_tangent(fraction: float) -> float:
    """The custom material's tan delta for fraction F of the wood rate (alpha = 90.96 f sqrt(eps_r) tan delta)."""
    return fraction * WOOD_RATE_DB_PER_M / (90.96 * 4.0 * math.sqrt(WOOD_EPS_R))


def run(label: str, params: dict, batches: list[tuple[list[str], float]]) -> Path:
    """Runs the harness on each batch (jobs, seconds) in turn; returns the output file."""
    d = OUT / label
    d.mkdir(parents=True, exist_ok=True)
    (d / "params.txt").write_text("".join(f"<{k}>{replay.sdf_value(v)}</{k}>" for k, v in params.items()))
    sim = d / "sim.txt"
    with open(sim, "w") as out:
        for i, (jobs, seconds) in enumerate(batches):
            (d / f"jobs{i}.txt").write_text("\n".join(jobs) + "\n")
            out.flush()
            subprocess.run([str(replay.HARNESS), str(d / "params.txt"), str(d / f"jobs{i}.txt"), f"{seconds:.3f}"],
                           stdout=out, stderr=subprocess.DEVNULL, check=True,
                           env={"GZ_PARTITION": f"{PRESET}_fit_{label}", "PATH": "/usr/bin:/bin"})
    return sim


def median_shift(prep_links, ref_links) -> float:
    """Median of the links' medians (gross 3 m excluded) minus the reference's."""
    def med(links):
        return float(np.median([np.median(p["kept"]) for p in P.prepare(links, P.GROSS_FAR_CM)]))
    return med(prep_links) - med(ref_links)


def pooled_shift(links, ref_links) -> float:
    """As step 5: median of the pooled errors (gross 3 m excluded) minus the reference's."""
    def med(ls):
        return float(np.median(np.concatenate([p["kept"] for p in P.prepare(ls, P.GROSS_FAR_CM)])))
    return med(links) - med(ref_links)


class Static:
    """The static tests with an obstacle of one of `kinds`, and los-data."""

    def __init__(self, root: Path, kinds, offsets, rng):
        self.tests = [s for s in dataset.load_static(root) if s.obstacle in kinds or s.name == "los-data"]
        self.offsets, self.seeds = offsets, [rng.randrange(1, 2**31 - 1) for _ in self.tests for _ in offsets]
        los = [np.median(s.errors_cm) for s in dataset.load_static(root) if s.group in static_cmp.LOS_GROUPS]
        self.los_real_median = float(np.mean(los))

    def jobs(self, label: str, material_of, only_obstacles: bool) -> list[str]:
        d = OUT / label
        (d / "setups").mkdir(parents=True, exist_ok=True)
        out, i = [], 0
        for s in self.tests:
            for rep, o in enumerate(self.offsets):
                seed = self.seeds[i]; i += 1
                if only_obstacles != bool(s.obstacle):
                    continue
                lines = [f"anchor {a} {x:.5f} {y:.5f} {z:.5f} {o[a]:.6f}" for a, (x, y, z) in sorted(s.anchors.items())]
                lines.append("tag 0 {:.5f} {:.5f} {:.5f}".format(*s.tag))
                if s.obstacle:
                    world = d / f"{s.name}.sdf"
                    world.write_text(obstacles.obstacle_world(
                        [obstacles.box_from_corners(s.name, material_of(s.obstacle), s.markers)], s.name))
                    lines.append(f"world {world}")
                setup = d / "setups" / f"{s.name}_r{rep}.txt"
                setup.write_text("\n".join(lines) + "\n")
                out.append(f"{setup} {seed} {s.group}-{s.name}|{rep}")
        return out

    def real_links(self):
        return {(s.obstacle or "los", s.name): {"err": s.errors_cm, "t_s": s.t_s, "k": len(s.tdoa_m), "n": 0, "d": 1.0}
                for s in self.tests}


class Flights:
    """Constellation 4 trials 1 (reference) and `trials`."""

    def __init__(self, root: Path, trials, offsets, rng):
        self.flights = [dataset.load_flight(n, root) for n in dataset.flight_names(root)
                        if n.startswith("const4-") and any(f"-trial{t}-" in n for t in (1, *trials))]
        self.spans = {f.name: flights_rep.span(f) for f in self.flights}
        self.offsets = offsets
        self.seeds = {f.name: [rng.randrange(1, 2**31 - 1) for _ in offsets] for f in self.flights}

    def batches(self, label: str, trial: int, boxes) -> list[tuple[list[str], float]]:
        """One harness batch per flight, each run for its own span."""
        d = OUT / label
        (d / "setups").mkdir(parents=True, exist_ok=True)
        world = None
        if boxes:
            world = d / f"trial{trial}.sdf"
            world.write_text(obstacles.obstacle_world(boxes, f"trial{trial}"))
        out = []
        for f in self.flights:
            if f"-trial{trial}-" not in f.name:
                continue
            start, end = self.spans[f.name]
            jobs = []
            track = d / f"{f.name}_track.txt"
            rows = f.track[(f.track[:, 0] >= start) & (f.track[:, 0] <= end)]
            track.write_text("".join(f"{t - start:.4f} {x:.4f} {y:.4f} {z:.4f}\n" for t, x, y, z in rows))
            for rep, o in enumerate(self.offsets):
                lines = [f"anchor {a} {x:.5f} {y:.5f} {z:.5f} {o[a]:.6f}" for a, (x, y, z) in sorted(f.anchors.items())]
                lines.append(f"tag 0 track {track}")
                if world:
                    lines.append(f"world {world}")
                setup = d / "setups" / f"{f.name}_r{rep}.txt"
                setup.write_text("\n".join(lines) + "\n")
                jobs.append(f"{setup} {self.seeds[f.name][rep]} {f.name}|{rep}")
            out.append((jobs, end - start))
        return out

    def by_pair(self, links, trial, pair, rep=None):
        return [v for k, v in links.items() if f"-trial{trial}-" in k[1] and k[2] == pair
                and (rep is None or k[3] == rep)]


def sim_static(sim: Path):
    raw, _ = compare.load_sim(sim)
    return {(group, name, rep): {**link, "n": 0, "d": 1.0} for (group, name, pair, rep), link in raw.items()}


def sim_flights(flights: Flights, sims):
    """{(env, flight, pair, rep): link} from several harness outputs (each flight ran in one of them)."""
    by_name = {f.name: f for f in flights.flights}
    out = {}
    for sim in sims:
        raw, _ = compare.load_sim(sim)
        for (const, rest, pair, rep), link in raw.items():
            name = f"{const}-{rest}"
            out[(by_name[name].trial, name, pair, rep)] = link
    return out


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ROOT
    if not replay.HARNESS.is_file():
        sys.exit(f"{replay.HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    base = yaml.safe_load((replay.PRESETS / f"{PRESET}.yaml").read_text())
    rng = random.Random(MASTER_SEED)
    off_static = [{a: rng.uniform(base["bias_min_cm"], base["bias_max_cm"]) for a in (1, 2)} for _ in range(REPLICATES)]
    off_flight = [{a: rng.uniform(base["bias_min_cm"], base["bias_max_cm"]) for a in range(8)} for _ in range(REPLICATES)]
    static = Static(root, (*WOOD_STATIC, "metal"), off_static, rng)
    flights = Flights(root, (WOOD_TRIAL, METAL_TRIAL), off_flight, rng)
    furniture = {"material_furniture_fit_permittivity": WOOD_EPS_R}

    # Runs: the references once, then one per candidate value.
    S = dataset.STATIC_DURATION_S
    tasks = {"ref_static": (base, [(static.jobs("ref_static", None, False), S)]),
             "ref_flights": (base, flights.batches("ref_flights", 1, []))}
    for frac in WOOD_FRACTIONS:
        p = {**base, **furniture, "material_furniture_fit_loss_tangent": loss_tangent(frac)}
        material = lambda kind: "furniture_fit" if kind in WOOD_STATIC else dataset.MATERIAL[kind]  # noqa: E731
        boxes = [obstacles.Box(b.name, "furniture_fit", b.centre, b.yaw, b.size) for b in obstacles.trial_boxes(WOOD_TRIAL)]
        tasks[f"wood_{frac:g}_static"] = (p, [([j for j in static.jobs(f"wood_{frac:g}_static", material, True)
                                                 if "-metal-" not in j], S)])
        tasks[f"wood_{frac:g}_flights"] = (p, flights.batches(f"wood_{frac:g}_flights", WOOD_TRIAL, boxes))
    for detour in METAL_DETOURS_DB:
        p = {**base, "material_metal_detour_loss_db": detour}
        tasks[f"metal_{detour:g}_static"] = (p, [([j for j in static.jobs(f"metal_{detour:g}_static", dataset.MATERIAL.get, True)
                                                   if "-metal-" in j], S)])
        tasks[f"metal_{detour:g}_flights"] = (p, flights.batches(f"metal_{detour:g}_flights", METAL_TRIAL,
                                                                 obstacles.trial_boxes(METAL_TRIAL)))
    with ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as pool:
        sims = dict(zip(tasks, pool.map(lambda kv: run(kv[0], *kv[1]), tasks.items())))
    print(f"{len(tasks)} harness runs, {REPLICATES} replicates each -> {OUT}")

    # Real shifts at the fitting points.
    real_s = static.real_links()
    ref_r = [real_s[("los", "los-data")]]
    real_f = {(f.trial, f.name, pair, None): v for (env, name, pair), v in
              flights_cmp.real_links(flights.flights, flights.spans).items()
              for f in flights.flights if f.name == name}
    target = {}
    for kind in (*WOOD_STATIC, "metal"):
        target[kind] = median_shift([v for k, v in real_s.items() if k[0] == kind], ref_r)
    for trial in (WOOD_TRIAL, METAL_TRIAL):
        for pair in BLOCKED_PAIRS:
            target[(trial, pair)] = pooled_shift(flights.by_pair(real_f, trial, pair), flights.by_pair(real_f, 1, pair))

    ref_static = sim_static(sims["ref_static"])
    reps = range(REPLICATES)

    def simulated(prefix):
        st = sim_static(sims[f"{prefix}_static"])
        fl = sim_flights(flights, [sims["ref_flights"], sims[f"{prefix}_flights"]])
        out = {}
        for kind in {k[1].rsplit("-", 1)[0] for k in st}:
            out[kind] = np.median([median_shift([v for k, v in st.items() if k[1].rsplit("-", 1)[0] == kind and k[2] == r],
                                                [v for k, v in ref_static.items() if k[1] == "los-data" and k[2] == r])
                                   for r in reps])
        trial = WOOD_TRIAL if prefix.startswith("wood") else METAL_TRIAL
        for pair in BLOCKED_PAIRS:
            out[(trial, pair)] = np.median([pooled_shift(flights.by_pair(fl, trial, pair, r), flights.by_pair(fl, 1, pair, r))
                                            for r in reps])
        return out

    def fit(name, prefix, values, points):
        print(f"\n{name}: shift at each fitting point, real and simulated (cm); RMS error over the points")
        header = "  ".join(f"{str(p):>16}" for p in points)
        print(f"  {'value':>8}  {header}  {'RMS':>6}")
        print(f"  {'real':>8}  " + "  ".join(f"{target[p]:>+16.1f}" for p in points))
        best = None
        for v in values:
            s = simulated(f"{prefix}_{v:g}")
            rms = math.sqrt(np.mean([(s[p] - target[p]) ** 2 for p in points]))
            print(f"  {v:>8g}  " + "  ".join(f"{s[p]:>+16.1f}" for p in points) + f"  {rms:>6.2f}")
            if best is None or rms < best[1]:
                best = (v, rms)
        print(f"  best: {best[0]:g} (RMS {best[1]:.2f} cm)")

    fit("Wooden furniture, fraction F of the ITU wood rate", "wood", WOOD_FRACTIONS,
        [*WOOD_STATIC, *((WOOD_TRIAL, p) for p in BLOCKED_PAIRS)])
    fit("Metal detour loss (dB)", "metal", METAL_DETOURS_DB,
        ["metal", *((METAL_TRIAL, p) for p in BLOCKED_PAIRS)])


if __name__ == "__main__":
    main()
