#!/usr/bin/env python3
"""Step 2: dropout against geometric loss (refit, 2026-12-18).

Same method as ../dws1000/04_dropout.py, so the two presets differ only by
their hardware. The plugin drops a range with probability
    p(L) = 1 - (1 - p_min) (1 - s(L) / s(L_max)),  s(L) = 1 / (1 + exp(-(L - L_c) / w)),
and always at or beyond L_max = max_link_loss_db (UWBGazeboSystem.cpp,
ComputeDropoutProbability).

- Attempts come from the round counter `Num`: a file's rounds are its highest
  `Num` + 1 (a lower bound). An anchor never heard in a file has 0
  successes; empty files count as 20 rounds. A corrupted exchange (see
  dataset.py) still arrived, so it counts as a success here.
- Loss is geometric, L = 20 log10(d); measured loss is shown for comparison.
- p_min is the lab's failure rate; L_max stays at 35 dB (unchanged from
  2026-11-18); L_c and w are fitted by binomial maximum likelihood over every
  lab and corridor link below L_max.

The 2026-11-18 values (fitted against measured loss, links that received
nothing left out) are printed alongside.

Usage: python3 02_dropout.py [path/to/data.zip]
"""

from __future__ import annotations

import sys
import zipfile
from pathlib import Path

import numpy as np
from scipy.optimize import minimize

import dataset

MAX_LINK_LOSS_DB = 35.0     # dwm3000evb_twr, unchanged
ONE_METRE_DBM = -61.0       # 2026-11-18 calibration: the 1 m level
EMPTY_FILE_ROUNDS = 20
CURRENT = (0.004, 28.0, 2.8)   # dwm3000evb_twr's p_min, L_c, w before this refit
LOSS_BINS_DB = [0, 12, 18, 22, 24, 26, 28, 30, 32, 35, 38]


def link_counts(zip_path: Path):
    """One record per (lab/corridor point, anchor): successes, attempts, losses."""
    z = zipfile.ZipFile(zip_path)
    geo = dataset.Geometry(z)
    out = []
    for folder, name, point in dataset.log_files(z):
        if folder not in ("lab", "corridor"):
            continue
        rows = dataset.read_log(z, name)
        rounds = max(r["Num"] for r in rows) + 1 if rows else EMPTY_FILE_ROUNDS
        for anchor in range(4):
            got = [r for r in rows if r["Anc"] == anchor]
            d = geo.true_m(folder, point, anchor)
            measured = ONE_METRE_DBM - float(np.median([r["rx_pwr"] for r in got])) if got else None
            out.append({"folder": folder, "anchor": anchor, "d": d, "k": len(got), "n": rounds,
                        "loss": 20 * np.log10(d), "measured": measured})
    return out


def p_drop(loss, p_min, l_c, w, l_max=MAX_LINK_LOSS_DB):
    s = lambda x: 1.0 / (1.0 + np.exp(-(x - l_c) / w))  # noqa: E731
    p = 1.0 - (1.0 - p_min) * (1.0 - s(loss) / s(l_max))
    return np.where(loss >= l_max, 1.0, p)


def report(links, key, title, models=None):
    print(f"\n{title}")
    head = f"  {'loss (dB)':<11} {'dist. (m)':<11} {'links':>5} {'received':>9}"
    if models:
        head += "".join(f" {name:>9}" for name in models)
    print(head)
    for lo, hi in zip(LOSS_BINS_DB, LOSS_BINS_DB[1:]):
        rs = [r for r in links if r[key] is not None and lo <= r[key] < hi]
        if not rs:
            continue
        k, n = sum(r["k"] for r in rs), sum(r["n"] for r in rs)
        line = f"  {lo:>4}-{hi:<6} {10 ** (lo / 20):>4.1f}-{10 ** (hi / 20):<6.1f} {len(rs):>5} {100 * k / n:>8.1f}%"
        for model in (models or {}).values():
            pred = np.mean([1 - p_drop(r[key], *model) for r in rs])
            line += f" {100 * pred:>8.1f}%"
        print(line)


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    links = link_counts(zip_path)

    lab = [r for r in links if r["folder"] == "lab"]
    p_min = 1 - sum(r["k"] for r in lab) / sum(r["n"] for r in lab)
    print(f"Lab ({len(lab)} links, all under 10 m): {100 * p_min:.2f} % of exchanges failed -> p_min")

    fit_links = [r for r in links if r["loss"] < MAX_LINK_LOSS_DB]
    loss = np.array([r["loss"] for r in fit_links])
    k = np.array([r["k"] for r in fit_links])
    n = np.array([r["n"] for r in fit_links])

    def nll(theta):
        l_c, log_w = theta
        p_ok = np.clip(1 - p_drop(loss, p_min, l_c, np.exp(log_w)), 1e-9, 1 - 1e-9)
        return -np.sum(k * np.log(p_ok) + (n - k) * np.log(1 - p_ok))

    res = minimize(nll, x0=[28.0, np.log(2.8)], method="Nelder-Mead")
    l_c, w = res.x[0], float(np.exp(res.x[1]))
    models = {"refit": (p_min, l_c, w), "current": CURRENT}

    report(links, "loss", "Received against geometric loss: real, refit and current preset", models)
    report(links, "measured", "Received against measured loss (links that received anything)")

    beyond = [r for r in links if r["loss"] >= MAX_LINK_LOSS_DB]
    kb, nb = sum(r["k"] for r in beyond), sum(r["n"] for r in beyond)
    print(f"\nAt or beyond L_max ({10 ** (MAX_LINK_LOSS_DB / 20):.0f} m): {len(beyond)} links, "
          f"{100 * kb / nb:.1f} % received (plugin: 0 %)")

    print("\nPreset values (refit / current):")
    print(f"  min_dropout_probability: {p_min:.4f} / {CURRENT[0]}")
    print(f"  dropout_center_loss_db: {l_c:.1f} / {CURRENT[1]}")
    print(f"  dropout_width_db: {w:.2f} / {CURRENT[2]}")
    print(f"  ({len(fit_links)} links in the fit, converged: {res.success})")


if __name__ == "__main__":
    main()
