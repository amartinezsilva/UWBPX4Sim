#!/usr/bin/env python3
"""Step 2: replay the Eliko run (experiment1_gt_v2) through the plugin with a preset.

Both robots move: the 4 anchors ride the UGV and the 2 tags the UAV. Each
antenna gets its own map-frame path (dataset.py: DLL pose and the arm from
params_dataset.yaml), sampled at its robot's DLL stamps, and is moved along
it with the harness's `track`. The tag's track carries the UAV's attitude.
No carrier box: eliko_twr has no body shadow, and 01_check.py found no
shadow on the UAV side.

Time: from the later of the two robots' first poses to the earlier of their
last poses; the start is kept in starts.txt to align the times. The real
run's driver gaps (no ranges 55-95 s, 4 of 8 pairs 125-165 s) are not
replayed as dropouts: 03_compare.py keeps only times where the real pair
reports.

One setup per tag (the harness names the anchor only). REPLICATES
replicates: each draws one offset per tag-anchor pair from the preset's
[bias_min_cm, bias_max_cm], passed as the anchor's fixed offset in that
tag's setup, and one room (field_seed), shared by both tags. Offsets and
seeds come from one generator with a fixed master seed.

Anchor ids in the harness are their index in sorted(dataset.ANCHORS); tag
labels are "<tag serial>|<replicate>". Output in build/replay_<NAME>/
(gitignored). Runs inside the container.

Usage: python3 02_replay.py PRESET [--as NAME] [--set KEY=VALUE ...]
  --set overrides a preset value, or sets one other presets use (for
  fitting); --as names the output,
  build/replay_<NAME>/ (default: the preset's name).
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
import replay  # noqa: E402

REPLICATES = 20
MASTER_SEED = 20261225
ANCHOR_IDS = {serial: i for i, serial in enumerate(sorted(dataset.ANCHORS))}


def parse_args(argv):
    preset, name, overrides = argv[0], argv[0], {}
    rest = iter(argv[1:])
    for arg in rest:
        if arg == "--as":
            name = next(rest)
        elif arg == "--set":
            key, value = next(rest).split("=", 1)
            overrides[key] = yaml.safe_load(value)
        else:
            sys.exit(f"unknown argument {arg}")
    return preset, name, overrides


def write_track(path, run, node, robot, start, end, attitude):
    """The node's map-frame path at its robot's DLL stamps within [start, end],
    times relative to start; with the robot's attitude if asked."""
    stamps = getattr(run, robot)[:, 0]
    t = stamps[(stamps >= start) & (stamps <= end)]
    p = run.position_of(node, t)
    rows = [t - start, p]
    if attitude:
        rows.append(getattr(run, robot)[(stamps >= start) & (stamps <= end), 4:8])
    path.write_text("".join(" ".join(f"{v:.6f}" for v in r) + "\n" for r in np.column_stack(rows)))


def main() -> None:
    preset, name_, overrides = parse_args(sys.argv[1:])
    if not replay.HARNESS.is_file():
        sys.exit(f"{replay.HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    out = HERE / "build" / f"replay_{name_}"
    params = yaml.safe_load((replay.PRESETS / f"{preset}.yaml").read_text())
    known = set().union(*(yaml.safe_load(f.read_text()) for f in replay.PRESETS.glob("*.yaml")))
    unknown = set(overrides) - known
    if unknown:
        sys.exit(f"--set: {sorted(unknown)} not a preset parameter")
    params.update(overrides)
    for sub in ("tracks", "setups", "jobs"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    (out / "params.txt").write_text("".join(f"<{k}>{replay.sdf_value(v)}</{k}>" for k, v in params.items()))

    run = dataset.load()
    start = max(run.ugv[0, 0], run.uav[0, 0])
    end = min(run.ugv[-1, 0], run.uav[-1, 0])
    (out / "starts.txt").write_text(f"{start:.6f}\n")

    rng = random.Random(MASTER_SEED)
    pairs = [(g, a) for g in sorted(dataset.TAGS) for a in sorted(dataset.ANCHORS)]
    offsets = [{p: rng.uniform(params["bias_min_cm"], params["bias_max_cm"]) for p in pairs}
               for _ in range(REPLICATES)]
    rooms = [rng.randrange(1, 2**31 - 1) for _ in range(REPLICATES)]
    (out / "offsets.txt").write_text("".join(
        f"{rep} room {rooms[rep]} " + " ".join(f"{g}-{a}:{o[(g, a)]:.3f}" for g, a in pairs) + "\n"
        for rep, o in enumerate(offsets)))

    for a in dataset.ANCHORS:
        write_track(out / "tracks" / f"anchor_{a}.txt", run, a, "ugv", start, end, attitude=False)
    sim = out / "sim.txt"
    sim.write_text("")
    for g in sorted(dataset.TAGS):
        track = out / "tracks" / f"tag_{g}.txt"
        write_track(track, run, g, "uav", start, end, attitude=True)
        jobs = []
        for rep, o in enumerate(offsets):
            setup = out / "setups" / f"{g}_r{rep}.txt"
            lines = [f"anchor {ANCHOR_IDS[a]} track {out / 'tracks' / f'anchor_{a}.txt'} {o[(g, a)]:.6f}"
                     for a in sorted(dataset.ANCHORS)]
            lines += [f"tag 0 track {track}", f"field_seed {rooms[rep]}"]
            setup.write_text("\n".join(lines) + "\n")
            jobs.append(f"{setup} {rng.randrange(1, 2**31 - 1)} {g}|{rep}")
        job_file = out / "jobs" / f"{g}.txt"
        job_file.write_text("\n".join(jobs) + "\n")
        with open(sim, "a") as f:
            subprocess.run([str(replay.HARNESS), str(out / "params.txt"), str(job_file), f"{end - start:.3f}"],
                           stdout=f, stderr=subprocess.DEVNULL, check=True,
                           env={"GZ_PARTITION": f"{name_}_eliko", "PATH": "/usr/bin:/bin"})
        print(f"tag {g}: {end - start:.1f} s, {REPLICATES} replicates", flush=True)
    n = sum(1 for line in open(sim) if line.startswith("M "))
    print(f"{n} simulated ranges -> {sim}")


if __name__ == "__main__":
    main()
