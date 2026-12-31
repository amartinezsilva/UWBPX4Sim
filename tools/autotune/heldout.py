"""Step 3: replays data left out of the fit through the real plugin and compares the errors.

Each device follows its own track; every real range is compared with the simulated one of the same
pair at the same moment. In TDOA every anchor is simulated against the first one: any pair is the
difference of two of those, since the plugin gives an anchor's arrival one error in every pair. The metrics are those of docs/validation.md (plugin_replay/protocol.py).
"""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

REPLAY = Path(__file__).resolve().parents[1] / "calibration" / "plugin_replay"
HARNESS = REPLAY / "build" / "harness"
sys.path.insert(0, str(REPLAY))
import protocol  # noqa: E402

REPLICATES = 20        # each with a new room, noise and offsets
BATCH = 4              # replicates per process
GAP_S = 2.0            # longer stretches without ranges are skipped
METRICS = (("noise W1", "Noise W1 (cm)", 2), ("total W1", "Total error W1 (cm)", 2),
           ("p95 |e|", "95th percentile of the error (cm)", 1), ("noise robust sd", "Noise robust sd (cm)", 2),
           ("short-term noise", "Short-term noise (cm)", 2), ("corr 0.1 m", "Correlation at 0.1 m", 2),
           ("corr 0.3 m", "Correlation at 0.3 m", 2), ("corr 1 m", "Correlation at 1 m", 2),
           ("tail %", "Tails (%)", 1), ("asymmetry", "Asymmetry", 2), ("gross % (>=1 m)", "Gross errors (%)", 2))


def _compress(t):
    """Maps times to a clock without the long gaps: (function, stretches as (start, end))."""
    u = np.unique(t)
    cut = np.flatnonzero(np.diff(u) > GAP_S)
    starts, ends = u[np.r_[0, cut + 1]], u[np.r_[cut, len(u) - 1]]
    at = np.r_[0, np.cumsum(ends - starts + 0.1)][:-1]

    def clock(x):
        i = np.clip(np.searchsorted(starts, x, side="right") - 1, 0, len(starts) - 1)
        return x - starts[i] + at[i]
    return clock, list(zip(starts, ends))


def _links(rec, mean_cm):
    """The real links, as protocol.py wants them, with the pairs' mean offset removed."""
    before, after = rec.line(-0.05), rec.line(0.05)
    err = 100 * (rec.range_m - rec.truth()) - (mean_cm or 0.0)
    speed = np.nan_to_num(np.linalg.norm(after - before, axis=1) / 0.1)
    out = {}
    for a, g, k in rec.links():
        if len(k) >= 5:
            out[(a, g)] = {"err": err[k], "t_s": rec.t[k], "speed": speed[k],
                           "ends": (rec.anchor_a[k[0]] if rec.tdoa else None, rec.anchor[k[0]])}
    return out


def _simulate(rec, params, real, clock, stretches):
    """One set of links per replicate, sampled when the real ranges were taken."""
    gaps = [np.median(np.diff(v["t_s"])) for v in real.values()]
    rate = float(np.clip(2 / max(np.median(gaps), 1e-3), 10, 75))      # so that no real range lacks its own
    grid = np.concatenate([np.append(np.arange(a, b, 0.02), b) for a, b in stretches])
    seconds = clock(np.array([stretches[-1][1]]))[0]
    text = {True: "true", False: "false"}
    names = {a: i for i, a in enumerate(sorted({a for v in real.values() for a in v["ends"] if a is not None}))}
    params = {**params, "update_rate_hz": rate, **({"tdoa_pairing": "reference"} if rec.tdoa else {})}

    def one(job):
        index, tag, batch = job
        with tempfile.TemporaryDirectory() as tmp:
            tmp, lines = Path(tmp), []
            mine = {a: v for (a, g), v in real.items() if g == tag}
            for kind, i, device in [("anchor", names[a], a) for a in (names if rec.tdoa else mine)] + [("tag", 0, tag)]:
                p = rec.position(device, grid)
                ok = np.isfinite(p).all(1)
                np.savetxt(tmp / f"{kind}{i}.txt", np.c_[clock(grid[ok]), p[ok]], fmt="%.5f")
                lines.append(f"{kind} {i} track {tmp}/{kind}{i}.txt\n")
            (tmp / "setup.txt").write_text("".join(lines))
            (tmp / "params.txt").write_text("".join(
                f"<{k}>{text[v] if isinstance(v, bool) else v}</{k}>" for k, v in params.items()))
            (tmp / "jobs.txt").write_text("".join(f"{tmp}/setup.txt {1000 * index + r + 1} {r}\n" for r in batch))
            out = subprocess.run([HARNESS, tmp / "params.txt", tmp / "jobs.txt", f"{seconds + 0.5:.2f}"], capture_output=True,
                                 text=True, check=True, env={"PATH": "/usr/bin:/bin",
                                                             "GZ_PARTITION": f"autotune_{os.getpid()}_{tmp.name}"}).stdout
        rows = {}
        for line in out.splitlines():
            if line.startswith("M "):
                _, r, a, t, truth, value = line.split()
                rows.setdefault((int(r), int(a.split("a")[-1])), []).append((float(t), float(value) - float(truth)))
        rows = {k: np.array(v) for k, v in rows.items()}

        def errors(r, first, anchor):
            """Rows (time, error) of an anchor's ranges, or of a TDOA pair."""
            none = np.empty((0, 2))
            b = rows.get((r, names[anchor]), none)
            if first is None or names[first] == 0:
                return b
            a = rows.get((r, names[first]), none)
            if names[anchor] == 0:
                return a * (1, -1)
            t, i, j = np.intersect1d(b[:, 0], a[:, 0], return_indices=True)
            return np.c_[t, b[i, 1] - a[j, 1]]
        sets = {r: {} for r in batch}
        for a, link in mine.items():
            want = clock(link["t_s"])
            for r in batch:
                got = errors(r, *link["ends"])
                if len(got) < 2:
                    continue
                i = np.clip(np.searchsorted(got[:, 0], want), 1, len(got) - 1)
                i -= want - got[i - 1, 0] < got[i, 0] - want
                ok = (np.abs(got[i, 0] - want) <= 0.6 / rate) & np.r_[True, np.diff(i) > 0]
                if ok.sum() >= 5:
                    sets[r][(a, tag)] = {"err": got[i[ok], 1], "t_s": link["t_s"][ok], "speed": link["speed"][ok]}
        return sets

    tags = sorted({g for _, g in real})
    batches = [range(b, min(b + BATCH, REPLICATES)) for b in range(0, REPLICATES, BATCH)]
    with ThreadPoolExecutor(max(1, min(8, (os.cpu_count() or 2) // 2))) as ex:
        parts = list(ex.map(one, [(i, g, b) for i, g in enumerate(tags) for b in batches]))
    return [{k: v for part in parts for k, v in part.get(r, {}).items()} for r in range(REPLICATES)]


def compare(rec, presets: dict, mean_cm: float | None) -> list[dict]:
    """One row per metric: its name, the real value, and (median, 5 %, 95 %) over replicates for each preset."""
    real = _links(rec, mean_cm)
    clock, stretches = _compress(np.concatenate([v["t_s"] for v in real.values()]))
    ready = protocol.prepare(list(real.values()))
    truth = protocol.statistics(ready)
    found = {}
    for name, params in presets.items():
        found[name] = []
        for links in _simulate(rec, params, real, clock, stretches):
            sim = protocol.prepare(list(links.values()))
            found[name].append({**protocol.statistics(sim, truth["tail threshold"]), **protocol.compare_sets(ready, sim)})
    rows = []
    for key, label, digits in METRICS:
        row = {"metric": label, "digits": digits, "real": truth.get(key),
               "sim": {n: protocol.summarise([s[key] for s in f]) for n, f in found.items()}}
        if row["real"] is None or np.isfinite(row["real"]):
            rows.append(row)
    return rows


def table(rows: list[dict]) -> str:
    names = list(rows[0]["sim"])
    out = ["| Metric | Real | " + " | ".join(names) + " |", "| --- | ---: |" + " ---: |" * len(names)]
    for r in rows:
        f = f"{{:.{r['digits']}f}}".format
        cells = [f"{f(m)} [{f(lo)}, {f(hi)}]" for m, lo, hi in r["sim"].values()]
        out.append(f"| {r['metric']} | {'' if r['real'] is None else f(r['real'])} | " + " | ".join(cells) + " |")
    return "\n".join(out)
