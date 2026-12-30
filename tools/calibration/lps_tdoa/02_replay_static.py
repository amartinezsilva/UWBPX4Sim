#!/usr/bin/env python3
"""Step 2: replay UTIL's static tests through the plugin with lps_tdoa.

Per test (dataset.load_static): anchors 1 and 2 and the tag at their Vicon
positions, so the plugin's pair a1a2 is UTIL's d_12. A test with an obstacle
on the anchor 1 - tag line also gets a world holding it: a solid box fitted
to its four top markers, from the floor (obstacles.box_from_corners), with
its material (dataset.MATERIAL) -- the preset's choice; the tests of
modelling each object's construction are in docs/validation.md. Each test is
run for STATIC_DURATION_S, as long as the real one.

REPLICATES replicates: each draws one offset per anchor from the preset's
[bias_min_cm, bias_max_cm] and uses it in every test (the same two radios
served them all), as the anchor's fixed offset (<uwb:bias_cm>). Offsets and
seeds come from one generator with a fixed master seed. Each replicate is
also one room: its tests share one noise field seed (field_seed), drawn from
a second generator so the offsets and seeds above don't change. In UTIL's
obstacle tests only the obstacle moves between placements, so the real
tests share one field too.

Labels are "<group>-<test>|<replicate>" (group: dist, angle, los, nlos).
Output in build/replay_static/ (gitignored): setups, worlds, jobs.txt,
offsets.txt and sim.txt (tools/calibration/plugin_replay/README.md). Runs inside
the container.

Usage: python3 02_replay_static.py [path/to/util/dataset]
"""

from __future__ import annotations

import random
import subprocess
import sys
from pathlib import Path

import yaml

import dataset
import obstacles

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import replay  # noqa: E402  (harness path and parameter rendering)

PRESET = "lps_tdoa"
OUT = HERE / "build" / "replay_static"
REPLICATES = 20
MASTER_SEED = 20261221


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ROOT
    if not replay.HARNESS.is_file():
        sys.exit(f"{replay.HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    params = yaml.safe_load((replay.PRESETS / f"{PRESET}.yaml").read_text())
    for sub in ("setups", "worlds"):
        (OUT / sub).mkdir(parents=True, exist_ok=True)
    (OUT / "params.txt").write_text("".join(f"<{k}>{replay.sdf_value(v)}</{k}>" for k, v in params.items()))

    tests = dataset.load_static(root)
    rng = random.Random(MASTER_SEED)
    offsets = [{a: rng.uniform(params["bias_min_cm"], params["bias_max_cm"]) for a in (1, 2)}
               for _ in range(REPLICATES)]
    field_rng = random.Random(MASTER_SEED + 1)
    room_seeds = [field_rng.randrange(1, 2**31 - 1) for _ in range(REPLICATES)]
    (OUT / "offsets.txt").write_text("".join(
        f"{rep} {o[1]:.3f} {o[2]:.3f}\n" for rep, o in enumerate(offsets)))

    jobs = []
    for s in tests:
        world = None
        if s.obstacle:
            box = obstacles.box_from_corners(s.name, dataset.MATERIAL[s.obstacle], s.markers)
            world = OUT / "worlds" / f"{s.name}.sdf"
            world.write_text(obstacles.obstacle_world([box], s.name))
        for rep, o in enumerate(offsets):
            setup = OUT / "setups" / f"{s.name}_r{rep}.txt"
            lines = [f"anchor {a} {x:.5f} {y:.5f} {z:.5f} {o[a]:.6f}" for a, (x, y, z) in sorted(s.anchors.items())]
            lines.append("tag 0 {:.5f} {:.5f} {:.5f}".format(*s.tag))
            if world:
                lines.append(f"world {world}")
            lines.append(f"field_seed {room_seeds[rep]}")
            setup.write_text("\n".join(lines) + "\n")
            jobs.append(f"{setup} {rng.randrange(1, 2**31 - 1)} {s.group}-{s.name}|{rep}")
    (OUT / "jobs.txt").write_text("\n".join(jobs) + "\n")

    sim = OUT / "sim.txt"
    with open(sim, "w") as out:
        subprocess.run([str(replay.HARNESS), str(OUT / "params.txt"), str(OUT / "jobs.txt"),
                        str(dataset.STATIC_DURATION_S)],
                       stdout=out, stderr=subprocess.DEVNULL, check=True,
                       env={"GZ_PARTITION": f"{PRESET}_static_replay", "PATH": "/usr/bin:/bin"})
    n = sum(1 for line in open(sim) if line.startswith("M "))
    print(f"{len(tests)} tests x {REPLICATES} replicates: {n} simulated TDOA -> {sim}")


if __name__ == "__main__":
    main()
