"""Replays a static campaign's geometry through the plugin (harness).

Shared by the calibrations of Santamaria-Pedrón et al.'s dataset
(tools/calibration/dws1000/, dwm3000evb/): their step scripts call run().

One setup per real position -- every lab and corridor point (empty files
included: the plugin decides what it receives) and the seven face-to-face
distances -- run with a preset for `replicates` replicates. As in the real
campaign, the same four anchors serve every position: each replicate draws
one offset per anchor, uniformly from the preset's [bias_min_cm,
bias_max_cm], and passes it to every setup of that replicate as the anchor's
fixed offset (<uwb:bias_cm>, which the plugin applies instead of a random
pair offset). Offsets and seeds come from one generator with a fixed master
seed, so the replay is reproducible.

Output in out_dir: setups/, jobs.txt, params.txt, offsets.txt and sim.txt
(the harness's output, see tools/calibration/plugin_replay/README.md). Runs inside the container.
"""

from __future__ import annotations

import os
import random
import subprocess
import sys
import zipfile
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
# UWB_HARNESS: another harness binary (the ablation driver points it at one
# built from a patched plugin); default, build.sh's.
HARNESS = Path(os.environ.get("UWB_HARNESS", HERE / "build" / "harness"))
# UWB_PRESETS_DIR: read presets from another directory (the ablation driver
# writes modified copies there); default, the repository's.
PRESETS = Path(os.environ.get("UWB_PRESETS_DIR", REPO / "uwb_gazebo_plugin" / "presets"))

FACE_TO_FACE_M = (0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0)


def sdf_value(v) -> str:
    return ("true" if v else "false") if isinstance(v, bool) else str(v)


def run(preset: str, dataset, out_dir: Path, zip_path: Path, *, replicates: int = 20,
        seconds: float = 10.0, master_seed: int = 20261218) -> Path:
    """Replays every position of `dataset` (a calibration's dataset module:
    Geometry, log_files, HEIGHT_M) with `preset`. Returns sim.txt's path."""
    if not HARNESS.is_file():
        sys.exit(f"{HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    params = yaml.safe_load((PRESETS / f"{preset}.yaml").read_text())
    (out_dir / "setups").mkdir(parents=True, exist_ok=True)
    (out_dir / "params.txt").write_text("".join(f"<{k}>{sdf_value(v)}</{k}>" for k, v in params.items()))

    # Positions: (label, {anchor id: (x, y)}, tag (x, y)).
    geo = dataset.Geometry(zipfile.ZipFile(zip_path))
    positions = []
    for folder, _, point in dataset.log_files(zipfile.ZipFile(zip_path)):
        if folder in ("lab", "corridor"):
            anchors = {a: geo.anchors[(folder, a)] for a in range(4)}
            positions.append((f"{folder}-{point}", anchors, geo.points[point]))
    for d in FACE_TO_FACE_M:
        positions.append((f"face-{d}", {0: (0.0, 0.0)}, (d, 0.0)))

    rng = random.Random(master_seed)
    lo, hi = params["bias_min_cm"], params["bias_max_cm"]
    h = dataset.HEIGHT_M
    jobs = []
    with open(out_dir / "offsets.txt", "w") as offsets:
        for rep in range(replicates):
            bias = {a: rng.uniform(lo, hi) for a in range(4)}
            offsets.write(f"{rep} " + " ".join(f"{bias[a]:.3f}" for a in range(4)) + "\n")
            for label, anchors, (tx, ty) in positions:
                setup = out_dir / "setups" / f"{label}_r{rep}.txt"
                lines = [f"anchor {a} {x} {y} {h} {bias[a]:.6f}" for a, (x, y) in anchors.items()]
                lines.append(f"tag 0 {tx} {ty} {h}")
                setup.write_text("\n".join(lines) + "\n")
                jobs.append(f"{setup} {rng.randrange(1, 2**31 - 1)} {label}|{rep}")
    (out_dir / "jobs.txt").write_text("\n".join(jobs) + "\n")

    print(f"{preset}: {len(positions)} positions x {replicates} replicates = {len(jobs)} jobs, {seconds:g} s each")
    sim = out_dir / "sim.txt"
    with open(sim, "w") as out:
        subprocess.run([str(HARNESS), str(out_dir / "params.txt"), str(out_dir / "jobs.txt"), str(seconds)],
                       stdout=out, stderr=subprocess.DEVNULL, check=True,
                       env={"GZ_PARTITION": f"{preset}_replay", "PATH": "/usr/bin:/bin"})
    n = sum(1 for line in open(sim) if line.startswith("R "))
    print(f"{n} simulated ranges -> {sim}")
    return sim
