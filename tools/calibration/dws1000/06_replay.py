#!/usr/bin/env python3
"""Step 6: replay the campaign's geometry through the plugin.

Writes one setup per real position -- every lab and corridor point (empty
corridor files included: the plugin decides what it receives) and the seven
face-to-face distances -- and runs tools/calibration/plugin_replay's
harness_twr on them with the dws1000_twr preset, for REPLICATES replicates.

As in the real campaign, the same four anchors serve every position: each
replicate draws one offset per anchor, uniformly from the preset's
[bias_min_cm, bias_max_cm], and passes it to every setup of that replicate as
the anchor's fixed offset (<uwb:bias_cm>, which the plugin applies instead of
a random pair offset). Offsets and seeds come from one generator with a fixed
master seed, so the replay is reproducible; the seeds are spread over 31 bits
(see plugin_replay/README.md on the plugin's generator).

Output: build/replay/ (gitignored): setups, jobs.txt, params.txt and
sim.txt, the harness's output. Runs inside the container.

Usage: python3 06_replay.py [path/to/data.zip]
"""

from __future__ import annotations

import random
import subprocess
import sys
import zipfile
from pathlib import Path

import yaml

import dataset

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
PRESET = REPO / "uwb_gazebo_plugin" / "presets" / "dws1000_twr.yaml"
HARNESS = REPO / "tools" / "calibration" / "plugin_replay" / "build" / "harness_twr"
OUT = HERE / "build" / "replay"

REPLICATES = 20
SECONDS = 10.0        # simulated time per position: 100 updates at 10 Hz
MASTER_SEED = 20261218
FACE_TO_FACE_M = (0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0)


def sdf_value(v) -> str:
    return ("true" if v else "false") if isinstance(v, bool) else str(v)


def main() -> None:
    zip_path = Path(sys.argv[1]) if len(sys.argv) > 1 else dataset.DEFAULT_ZIP
    if not HARNESS.is_file():
        sys.exit(f"{HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    preset = yaml.safe_load(PRESET.read_text())
    (OUT / "setups").mkdir(parents=True, exist_ok=True)
    (OUT / "params.txt").write_text("".join(f"<{k}>{sdf_value(v)}</{k}>" for k, v in preset.items()))

    # Positions: (label, {anchor id: (x, y)}, tag (x, y)).
    geo = dataset.Geometry(zipfile.ZipFile(zip_path))
    positions = []
    for folder, _, point in dataset.log_files(zipfile.ZipFile(zip_path)):
        if folder in ("lab", "corridor"):
            anchors = {a: geo.anchors[(folder, a)] for a in range(4)}
            positions.append((f"{folder}-{point}", anchors, geo.points[point]))
    for d in FACE_TO_FACE_M:
        positions.append((f"face-{d}", {0: (0.0, 0.0)}, (d, 0.0)))

    rng = random.Random(MASTER_SEED)
    lo, hi = preset["bias_min_cm"], preset["bias_max_cm"]
    h = dataset.HEIGHT_M
    jobs = []
    with open(OUT / "offsets.txt", "w") as offsets:
        for rep in range(REPLICATES):
            bias = {a: rng.uniform(lo, hi) for a in range(4)}
            offsets.write(f"{rep} " + " ".join(f"{bias[a]:.3f}" for a in range(4)) + "\n")
            for label, anchors, (tx, ty) in positions:
                setup = OUT / "setups" / f"{label}_r{rep}.txt"
                lines = [f"anchor {a} {x} {y} {h} {bias[a]:.6f}" for a, (x, y) in anchors.items()]
                lines.append(f"tag 0 {tx} {ty} {h}")
                setup.write_text("\n".join(lines) + "\n")
                jobs.append(f"{setup} {rng.randrange(1, 2**31 - 1)} {label}|{rep}")
    (OUT / "jobs.txt").write_text("\n".join(jobs) + "\n")

    print(f"{len(positions)} positions x {REPLICATES} replicates = {len(jobs)} jobs, {SECONDS:g} s each")
    with open(OUT / "sim.txt", "w") as out:
        subprocess.run([str(HARNESS), str(OUT / "params.txt"), str(OUT / "jobs.txt"), str(SECONDS)],
                       stdout=out, stderr=subprocess.DEVNULL, check=True,
                       env={"GZ_PARTITION": "dws1000_replay", "PATH": "/usr/bin:/bin"})
    n = sum(1 for line in open(OUT / "sim.txt") if line.startswith("R "))
    print(f"{n} simulated ranges -> {OUT / 'sim.txt'}")


if __name__ == "__main__":
    main()
