#!/usr/bin/env python3
"""Step 2: replay the 12 TWR flights through the plugin with lps_twr.

Per flight: the 8 anchors at their surveyed positions, and the tag following
the flight's recorded OptiTrack path over its flying part (z above 0.3 m,
the lag applied; dataset.py), with the harness's `track`. Each flight is run
for its own flying duration, so the tag never waits at the end of its path.

REPLICATES replicates: each draws one offset per anchor from the preset's
[bias_min_cm, bias_max_cm] and uses it in every flight (the same 8 radios
flew them all), passed as the anchor's fixed offset (<uwb:bias_cm>). Offsets
and seeds come from one generator with a fixed master seed.

Labels are "<fit|heldout>-<flight>|<replicate>". Output in build/replay/
(gitignored): tracks, setups, jobs and sim.txt (see
tools/calibration/plugin_replay/README.md). Runs inside the container.

Usage: python3 02_replay.py [path/to/uwb_dataset.zip]
"""

from __future__ import annotations

import random
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

import dataset

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import replay  # noqa: E402  (harness path and parameter rendering)

PRESET = "lps_twr"
OUT = HERE / "build" / "replay"
REPLICATES = 20
MASTER_SEED = 20261220


def flying_span(flight):
    """(start, end) of the flying part, on the ranges' clock."""
    t = np.sort(np.concatenate([r[:, 0] for r in flight.ranges.values()]))
    t = t[flight.flying(t)]
    return t[0], t[-1]


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    if not replay.HARNESS.is_file():
        sys.exit(f"{replay.HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    params = yaml.safe_load((replay.PRESETS / f"{PRESET}.yaml").read_text())
    for sub in ("tracks", "setups", "jobs"):
        (OUT / sub).mkdir(parents=True, exist_ok=True)
    (OUT / "params.txt").write_text("".join(f"<{k}>{replay.sdf_value(v)}</{k}>" for k, v in params.items()))

    flights, anchors = dataset.load(zip_path)
    rng = random.Random(MASTER_SEED)
    offsets = [{a: rng.uniform(params["bias_min_cm"], params["bias_max_cm"]) for a in anchors}
               for _ in range(REPLICATES)]
    (OUT / "offsets.txt").write_text("".join(
        f"{rep} " + " ".join(f"{o[a]:.3f}" for a in sorted(o)) + "\n" for rep, o in enumerate(offsets)))

    sim = OUT / "sim.txt"
    sim.write_text("")
    for f in flights:
        start, end = flying_span(f)
        rows = f.track[(f.track[:, 0] >= start) & (f.track[:, 0] <= end)]
        track = OUT / "tracks" / f"{f.name}.txt"
        track.write_text("".join(f"{t - start:.4f} {x:.4f} {y:.4f} {z:.4f}\n" for t, x, y, z in rows))
        label = f"{'heldout' if f.held_out else 'fit'}-{f.name}"
        jobs = []
        for rep, o in enumerate(offsets):
            setup = OUT / "setups" / f"{f.name}_r{rep}.txt"
            lines = [f"anchor {a} {x} {y} {z} {o[a]:.6f}" for a, (x, y, z) in sorted(anchors.items())]
            lines.append(f"tag 0 track {track}")
            setup.write_text("\n".join(lines) + "\n")
            jobs.append(f"{setup} {rng.randrange(1, 2**31 - 1)} {label}|{rep}")
        job_file = OUT / "jobs" / f"{f.name}.txt"
        job_file.write_text("\n".join(jobs) + "\n")
        with open(sim, "a") as out:
            subprocess.run([str(replay.HARNESS), str(OUT / "params.txt"), str(job_file), f"{end - start:.3f}"],
                           stdout=out, stderr=subprocess.DEVNULL, check=True,
                           env={"GZ_PARTITION": f"{PRESET}_replay", "PATH": "/usr/bin:/bin"})
        print(f"{label}: {end - start:.1f} s, {REPLICATES} replicates")
    n = sum(1 for line in open(sim) if line.startswith("M "))
    print(f"{n} simulated ranges -> {sim}")


if __name__ == "__main__":
    main()
