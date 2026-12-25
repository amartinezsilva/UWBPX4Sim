#!/usr/bin/env python3
"""Step 3: UTIL's static tests against their replay, with the protocol.

docs/validation.md, Method. A link is one test's pair a1a2 (d_12): its
errors in row order, at the reconstructed times (dataset.STATIC_DURATION_S
over the rows), and its d set to d_2 / d_1, so that 20 log10(d) is L_2 - L_1
(compare.evaluate, quantity "TDOA"). Reception isn't measured (the files
hold received values only), so the PRR reads "not measured".

- LOS: the distance and angle tests and the NLOS tests' obstacle-free
  reference (los-data), one environment; gross outliers 1 m or more.
- NLOS: the anTag tests, one environment per obstacle, gross outliers 3 m
  or more (docs/validation.md, Metrics); and the NLOS block: per obstacle,
  the shift of the median and the change of the noise's robust sd against
  los-data, real against simulated (each replicate against its own
  los-data).

Real-against-real reference: each test's first half minute against its
second half (same radios and geometry: a floor for both total and noise).
Mean offset: the real data's mean of the LOS tests' medians minus the
simulated one (the plugin's offsets are centred on zero, and its
received-power bias already applies at each test's geometry), computed here
and removed from the real errors. Resolution: one DW1000 tick (4.69 mm).
In-sample: lps_tdoa was calibrated on these tests (noise and power bias on
LOS, materials on anTag).

Figures: docs/images/lps_tdoa_static.png (LOS), lps_tdoa_static_nlos.png
(all obstacles) and lps_tdoa_static_shift.png (the NLOS block per material).
Runs inside the container.

Usage: python3 03_compare_static.py [path/to/util/dataset]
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

SIM = HERE / "build" / "replay_static" / "sim.txt"
IMAGES = HERE.parents[2] / "docs" / "images"
PAIR = "a1a2"
RESOLUTION_CM = 100 * dataset.RESOLUTION_M
LOS_GROUPS = ("dist", "angle", "los")


def ratio(test) -> float:
    return float(np.linalg.norm(test.tag - test.anchors[2]) / np.linalg.norm(test.tag - test.anchors[1]))


def env_of(test) -> str:
    return "los" if test.group in LOS_GROUPS else test.obstacle


def links(tests, sim, offset_cm):
    """Real {(env, test, pair): link} and simulated {(env, test, pair, rep): link}."""
    by_name = {s.name: s for s in tests}
    real = {(env_of(s), s.name, PAIR): {"d": ratio(s), "err": s.errors_cm - offset_cm, "t_s": s.t_s,
                                         "k": len(s.tdoa_m), "n": 0}
            for s in tests}
    out = {}
    for (group, name, pair, rep), link in sim.items():
        s = by_name[name]
        out[(env_of(s), name, pair, rep)] = {**link, "d": ratio(s), "n": 0}
    return real, out


def halves(real):
    """The real-against-real reference: {env: (first halves, second halves)}, and "all"."""
    ref = {}
    for env in {k[0] for k in real}:
        a, b = [], []
        for k, v in real.items():
            if k[0] != env:
                continue
            h = len(v["err"]) // 2
            a.append({**v, "err": v["err"][:h], "t_s": v["t_s"][:h]})
            b.append({**v, "err": v["err"][h:], "t_s": v["t_s"][h:]})
        ref[env] = (a, b)
    ref["all"] = tuple(sum((ref[e][i] for e in ref if e != "all"), []) for i in (0, 1))
    return ref


def nlos_block(real, sim, figure: Path) -> None:
    reps = sorted({k[3] for k in sim})
    rows = []  # (kind, real shift, real sd, real placement shifts, sim shift, sim sd)

    def summary(links_of):
        """(median of the tests' medians, noise robust sd) of a set of links."""
        prep = P.prepare(links_of, P.GROSS_FAR_CM)
        med = float(np.median([np.median(p["kept"]) for p in prep]))
        return med, P.statistics(prep, dither_cm=RESOLUTION_CM)["noise robust sd"]

    ref_r = summary([real[("los", "los-data", PAIR)]])
    ref_s = {r: summary([sim[("los", "los-data", PAIR, r)]]) for r in reps}
    print("\nNLOS block: against the obstacle-free reference (los-data), real / simulated "
          "median [5-95 %] over replicates (cm)")
    print(f"  {'obstacle':<16} {'shift real':>10} {'shift sim':>24} {'sd change real':>15} {'sd change sim':>24}")
    for kind in dataset.OBSTACLE_KINDS:
        r = summary([v for k, v in real.items() if k[0] == kind])
        shift_s, sd_s, sd_abs = [], [], []
        for rep in reps:
            s = summary([v for k, v in sim.items() if k[0] == kind and k[3] == rep])
            shift_s.append(s[0] - ref_s[rep][0]); sd_s.append(s[1] - ref_s[rep][1]); sd_abs.append(s[1])
        m, lo, hi = P.summarise(shift_s); m2, lo2, hi2 = P.summarise(sd_s)
        print(f"  {kind:<16} {r[0] - ref_r[0]:>+10.1f} {m:>+9.1f} [{lo:+.1f}, {hi:+.1f}]"
              f" {r[1] - ref_r[1]:>+15.1f} {m2:>+9.1f} [{lo2:+.1f}, {hi2:+.1f}]")
        compare.record(figure.stem, kind, "NLOS shift", r[0] - ref_r[0], (m, lo, hi))
        compare.record(figure.stem, kind, "NLOS sd change", r[1] - ref_r[1], (m2, lo2, hi2))
        placements = [summary([v])[0] - ref_r[0] for k, v in real.items() if k[0] == kind]
        rows.append((kind, r[0] - ref_r[0], r[1], placements, m, float(np.median(sd_abs))))
    shift_figure(rows, figure)


def shift_figure(rows, figure: Path) -> None:
    """Shift per material, real against simulated, with +-1 noise robust sd."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    real_c, sim_c = "#1f4e79", "#e07b28"
    fig, ax = plt.subplots(figsize=(7, 4.6))
    x = np.arange(len(rows))
    ax.axhline(0, color="0.7", lw=1)
    for i, (_, shift_r, sd_r, placements, shift_s, sd_s) in enumerate(rows):
        ax.errorbar(i - 0.12, shift_r, yerr=sd_r, fmt="o", color=real_c, capsize=3,
                    label="real (UTIL)" if i == 0 else None)
        ax.plot(np.full(len(placements), i - 0.28), placements, ".", color=real_c, alpha=0.5, ms=5,
                label="real, each placement" if i == 0 else None)
        ax.errorbar(i + 0.12, shift_s, yerr=sd_s, fmt="s", color=sim_c, capsize=3,
                    label="simulated" if i == 0 else None)
    ax.set_xticks(x, [r[0] for r in rows], rotation=20)
    ax.set_ylabel("TDOA error shift [cm]")
    ax.set_title("Obstacle on the anchor 1-tag line: shift from LOS, +-1 noise robust sd")
    ax.legend(loc="lower left")
    fig.tight_layout()
    figure = compare.figure_path(figure)
    fig.savefig(figure, dpi=150)
    plt.close(fig)
    print(f"Figure saved to {figure}")


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ROOT
    tests = dataset.load_static(root)
    sim_raw, _ = compare.load_sim(SIM)

    los_real = [np.median(s.errors_cm) for s in tests if s.group in LOS_GROUPS]
    los_sim = [np.median(v["err"]) for k, v in sim_raw.items() if k[0] in LOS_GROUPS]
    offset = float(np.mean(los_real) - np.mean(los_sim))
    print(f"Mean offset removed from the real errors: {offset:+.2f} cm "
          f"(real LOS medians {np.mean(los_real):+.2f}, simulated {np.mean(los_sim):+.2f})")

    real, sim = links(tests, sim_raw, offset)
    ref = halves(real)
    print("\n=== LOS (distance, angle and reference tests) ===")
    compare.evaluate({k: v for k, v in real.items() if k[0] == "los"}, {},
                     {k: v for k, v in sim.items() if k[0] == "los"}, {},
                     IMAGES / "lps_tdoa_static.png", envs=("los",), resolution_cm=RESOLUTION_CM,
                     reference={"los": ref["los"]}, quantity="TDOA", bin_min_links=1)
    print("\n=== NLOS (obstacle on the anchor 1 - tag line), gross outliers 3 m or more ===")
    kinds = tuple(dataset.OBSTACLE_KINDS)
    compare.evaluate({k: v for k, v in real.items() if k[0] in kinds}, {},
                     {k: v for k, v in sim.items() if k[0] in kinds}, {},
                     IMAGES / "lps_tdoa_static_nlos.png", envs=kinds, resolution_cm=RESOLUTION_CM,
                     reference={**{k: ref[k] for k in kinds},
                                "all": tuple(sum((ref[k][i] for k in kinds), []) for i in (0, 1))},
                     exclude_cm=P.GROSS_FAR_CM, quantity="TDOA", bin_min_links=1)
    nlos_block(real, sim, IMAGES / "lps_tdoa_static_shift.png")


if __name__ == "__main__":
    main()
