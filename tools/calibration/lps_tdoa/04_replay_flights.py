#!/usr/bin/env python3
"""Step 4: replay UTIL's TDOA2 flights through the plugin with lps_tdoa.

Per flight (dataset.flight_names): the constellation's 8 anchors at their
surveyed antenna centres, and the tag following its Vicon path (antenna
offset applied; dataset.py) with the harness's `track`, over the span where
the TDOA log and the track overlap. Constellation 4's trials 2-4 also get a
world holding that trial's surveyed obstacles (obstacles.trial_boxes). The
preset's consecutive pairing gives UTIL's TDOA2 ring, (0,1) ... (7,0).

REPLICATES replicates: each draws one offset per anchor from the preset's
[bias_min_cm, bias_max_cm] and uses it in every flight (the same radios flew
them all), as the anchor's fixed offset (<uwb:bias_cm>). Offsets and seeds
come from one generator with a fixed master seed.

Labels are "<flight>|<replicate>" (e.g. "const4-trial2-tdoa2-traj1|3"), with
times from the span's start. Output in build/replay_flights/ (gitignored):
tracks, setups, worlds, jobs, offsets.txt, spans.txt and sim.txt
(tools/calibration/plugin_replay/README.md). Runs inside the container.

Usage: python3 04_replay_flights.py [path/to/util/dataset]
"""

from __future__ import annotations

import random
import subprocess
import sys
from pathlib import Path

import numpy as np
import yaml

import dataset
import obstacles

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import replay  # noqa: E402  (harness path and parameter rendering)

PRESET = "lps_tdoa"
OUT = HERE / "build" / "replay_flights"
REPLICATES = 20
MASTER_SEED = 20261223


def span(flight) -> tuple[float, float]:
    """Where the TDOA log and the Vicon track overlap."""
    t = np.concatenate([r[:, 0] for r in flight.tdoa.values()])
    return max(t.min(), flight.track[0, 0]), min(t.max(), flight.track[-1, 0])


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ROOT
    if not replay.HARNESS.is_file():
        sys.exit(f"{replay.HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    params = yaml.safe_load((replay.PRESETS / f"{PRESET}.yaml").read_text())
    for sub in ("tracks", "setups", "worlds", "jobs"):
        (OUT / sub).mkdir(parents=True, exist_ok=True)
    (OUT / "params.txt").write_text("".join(f"<{k}>{replay.sdf_value(v)}</{k}>" for k, v in params.items()))

    rng = random.Random(MASTER_SEED)
    offsets = [{a: rng.uniform(params["bias_min_cm"], params["bias_max_cm"]) for a in range(8)}
               for _ in range(REPLICATES)]
    (OUT / "offsets.txt").write_text("".join(
        f"{rep} " + " ".join(f"{o[a]:.3f}" for a in sorted(o)) + "\n" for rep, o in enumerate(offsets)))

    sim = OUT / "sim.txt"
    sim.write_text("")
    spans = []
    for name in dataset.flight_names(root):
        f = dataset.load_flight(name, root)
        start, end = span(f)
        spans.append(f"{name} {start:.4f} {end:.4f}\n")
        rows = f.track[(f.track[:, 0] >= start) & (f.track[:, 0] <= end)]
        track = OUT / "tracks" / f"{name}.txt"
        track.write_text("".join(f"{t - start:.4f} {x:.4f} {y:.4f} {z:.4f}\n" for t, x, y, z in rows))
        world = None
        if f.constellation == 4 and obstacles.trial_boxes(f.trial):
            world = OUT / "worlds" / f"trial{f.trial}.sdf"
            world.write_text(obstacles.obstacle_world(obstacles.trial_boxes(f.trial), f"trial{f.trial}"))
        jobs = []
        for rep, o in enumerate(offsets):
            setup = OUT / "setups" / f"{name}_r{rep}.txt"
            lines = [f"anchor {a} {x:.5f} {y:.5f} {z:.5f} {o[a]:.6f}" for a, (x, y, z) in sorted(f.anchors.items())]
            lines.append(f"tag 0 track {track}")
            if world:
                lines.append(f"world {world}")
            setup.write_text("\n".join(lines) + "\n")
            jobs.append(f"{setup} {rng.randrange(1, 2**31 - 1)} {name}|{rep}")
        job_file = OUT / "jobs" / f"{name}.txt"
        job_file.write_text("\n".join(jobs) + "\n")
        with open(sim, "a") as out:
            subprocess.run([str(replay.HARNESS), str(OUT / "params.txt"), str(job_file), f"{end - start:.3f}"],
                           stdout=out, stderr=subprocess.DEVNULL, check=True,
                           env={"GZ_PARTITION": f"{PRESET}_flight_replay", "PATH": "/usr/bin:/bin"})
        print(f"{name}: {end - start:.1f} s, {f.obstacles}, {REPLICATES} replicates", flush=True)
    (OUT / "spans.txt").write_text("".join(spans))
    n = sum(1 for line in open(sim) if line.startswith("M "))
    print(f"{n} simulated TDOA -> {sim}")


if __name__ == "__main__":
    main()
