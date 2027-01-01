#!/usr/bin/env python3
"""Step 8: replay Cases I and III through the plugin with dwm1001dev_twr.

Uses tools/calibration/plugin_replay's harness (build it first). Pair offsets
are the plugin's own random draws (apply_pair_bias), a new seed per job, as a
user of the preset gets them.

- Case I: one pair face to face at each of the 24 distances, 1-50 m.
- Case III: each layout's 8 robots at their OptiTrack positions. The harness
  takes one tag per setup, so a layout is 7 setups: robot i as the tag,
  robots j > i as anchors, which covers its 28 pairs once.

REPLICATES replicates of SECONDS simulated seconds each. Output in
build/replay/ (gitignored): setups, jobs.txt, params.txt and sim.txt (see
tools/calibration/plugin_replay/README.md). Runs inside the container (ROS 2 for the poses).

Usage: python3 08_replay.py [dataset dir, default ~/datasets/tiers_uwb]
"""

from __future__ import annotations

import random
import statistics
import subprocess
import sys
from pathlib import Path

import yaml

import bags
import dataset

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "plugin_replay"))
import replay  # noqa: E402  (harness path and parameter rendering)

PRESET = "dwm1001dev_twr"
OUT = HERE / "build" / "replay"
REPLICATES = 20
SECONDS = 10.0
MASTER_SEED = 20261218
HEIGHT_M = 1.0   # Case I: both nodes at the same height (only the distance matters)


def main() -> None:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else bags.DEFAULT_DIR
    if not replay.HARNESS.is_file():
        sys.exit(f"{replay.HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    params = yaml.safe_load((replay.PRESETS / f"{PRESET}.yaml").read_text())
    (OUT / "setups").mkdir(parents=True, exist_ok=True)
    (OUT / "params.txt").write_text("".join(f"<{k}>{replay.sdf_value(v)}</{k}>" for k, v in params.items()))

    # Setups: (label, [anchor lines], tag line). Anchor ids are the real node ids.
    setups = []
    for d in sorted({r.nominal_m for r in dataset.load(root / "final_data.csv")}):
        setups.append((f"case1-{d:g}", [f"anchor 0 0 0 {HEIGHT_M}"], f"tag 0 {d} 0 {HEIGHT_M}"))
    for db in sorted((root / "case_3").glob("*/*.db3")):
        _, poses = bags.read(db)
        pos = {int(b.removeprefix("turtlebot")): [statistics.median(p[c] for p in ps) for c in (1, 2, 3)]
               for b, ps in poses.items()}
        layout = db.parent.name.split("_")[0]
        for i in range(1, 8):
            anchors = [f"anchor {j} {pos[j][0]} {pos[j][1]} {pos[j][2]}" for j in range(i + 1, 9)]
            setups.append((f"case3-{layout}-{i}", anchors, f"tag 0 {pos[i][0]} {pos[i][1]} {pos[i][2]}"))

    rng = random.Random(MASTER_SEED)
    jobs = []
    for rep in range(REPLICATES):
        for label, anchors, tag in setups:
            path = OUT / "setups" / f"{label}_r{rep}.txt"
            path.write_text("\n".join(anchors + [tag]) + "\n")
            jobs.append(f"{path} {rng.randrange(1, 2**31 - 1)} {label}|{rep}")
    (OUT / "jobs.txt").write_text("\n".join(jobs) + "\n")

    print(f"{PRESET}: {len(setups)} setups x {REPLICATES} replicates = {len(jobs)} jobs, {SECONDS:g} s each")
    with open(OUT / "sim.txt", "w") as out:
        subprocess.run([str(replay.HARNESS), str(OUT / "params.txt"), str(OUT / "jobs.txt"), str(SECONDS)],
                       stdout=out, stderr=subprocess.DEVNULL, check=True,
                       env={"GZ_PARTITION": f"{PRESET}_replay", "PATH": "/usr/bin:/bin"})
    n = sum(1 for line in open(OUT / "sim.txt") if line.startswith("R "))
    print(f"{n} simulated ranges -> {OUT / 'sim.txt'}")


if __name__ == "__main__":
    main()
