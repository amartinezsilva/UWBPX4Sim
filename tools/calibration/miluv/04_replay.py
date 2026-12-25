#!/usr/bin/env python3
"""Step 4: replay MILUV's flights through the plugin with an existing preset.

Out of sample: nothing in the preset was fitted on MILUV. Tag-anchor links
only; drone-to-drone links come later as a case of their own.

Experiments (config/experiments.csv): every flight with 6 anchors, except
the cir* runs (0.1-0.4 Hz per pair) and the static and single-anchor runs.
Environments: "one" (one drone), "three" (three drones), "obstacles"
(obstacles_1_random3_0b; the obstacles barely matter, 03_obstacles.py).

Per experiment and tag: the 6 anchors at their Vicon positions, and the tag
following its own recorded path (Vicon pose and moment arm, dataset.py)
from its first to its last flying sample (tag above FLYING_Z_M), with the
harness's `track`, with the drone's attitude; the tag's flying start is
kept in starts.txt to align times. One setup per tag, since the harness's
output names the anchor only.

The carrier: each tag rides on its drone's body, the harness's `carrier`
box, centred on the drone (at minus the tag's moment arm, in the body frame).
MILUV's airframe (Uvify IFO-S) isn't documented: ASSUMPTION, the x500's
base_link box, CARRIER_SIZE_M. crosses_carrier() is the same test, for the
comparisons.

REPLICATES replicates. Each draws one offset per tag-anchor pair from the
preset's [bias_min_cm, bias_max_cm], kept in every experiment (the same
radios flew them all), passed as the anchor's fixed offset in that tag's
setup; and each replicate is one room (field_seed), shared by every
experiment, since the flights share the arena. Offsets and seeds come from
one generator with a fixed master seed.

Labels are "<env>-<experiment>.t<tag>|<replicate>". Output in
build/replay_<preset>/ (gitignored). Runs inside the container.

Usage: python3 04_replay.py PRESET [--as NAME] [--set KEY=VALUE ...] [miluv_root]
  --set overrides a preset value (for fitting); --as names the output,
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
MASTER_SEED = 20261224
FLYING_Z_M = 0.3
EXCLUDED_TRAJECTORIES = {"Static", "Linear", "Angular"}
CARRIER_SIZE_M = (0.35, 0.35, 0.05)
ENDPOINT_MARGIN_M = 0.02          # the presets' nlos_endpoint_margin_m


def flights(root):
    """(env, experiment name) of every flight replayed."""
    out = []
    for r in dataset.experiments(root):
        if r["cir_bool"] == "true" or r["trajectory"] in EXCLUDED_TRAJECTORIES or r["num_anchors"] != "6":
            continue
        env = "obstacles" if r["obstacles_bool"] == "true" else ("one" if r["num_robots"] == "1" else "three")
        out.append((env, r["experiment"]))
    return out


def tag_ids(exp):
    nodes = set(dataset.column(exp, "from_id")) | set(dataset.column(exp, "to_id"))
    return sorted(int(n) for n in nodes if int(n) not in exp.anchors)


def tag_track(exp, tag):
    """Rows (t, x, y, z, qx, qy, qz, qw) of the tag's path and its drone's
    attitude at Vicon's samples, flying span only."""
    track = exp.tracks[exp.robot_of(tag)]
    t = track[:, 0]
    p = exp.position_of(tag, t)
    fly = np.flatnonzero(p[:, 2] > FLYING_Z_M)
    a, b = fly[0], fly[-1] + 1
    return np.column_stack([t[a:b], p[a:b], track[a:b, 4:8]])


def crosses_carrier(exp, tag, other_pos, t):
    """Whether the segment from the tag to other_pos (n x 3) crosses its own
    drone's carrier box at times t, as the plugin's chord test does
    (ENDPOINT_MARGIN_M ignored at each end)."""
    pos, rot = exp.pose_at(exp.robot_of(tag), t)
    arm = np.asarray(exp.arms[int(tag)], float)
    a = np.broadcast_to(arm, (len(t), 3))                       # tag in the body frame, box at the origin
    q = np.einsum("nji,nj->ni", rot, np.asarray(other_pos, float) - pos)   # R^T (p - c)
    u = q - a
    length = np.linalg.norm(u, axis=1)
    half = np.asarray(CARRIER_SIZE_M) / 2
    lo = np.full(len(t), 0.0) + ENDPOINT_MARGIN_M / length
    hi = 1.0 - ENDPOINT_MARGIN_M / length
    with np.errstate(divide="ignore", invalid="ignore"):
        for i in range(3):
            t1, t2 = (-half[i] - a[:, i]) / u[:, i], (half[i] - a[:, i]) / u[:, i]
            flat = np.abs(u[:, i]) < 1e-12
            inside = np.abs(a[:, i]) <= half[i]
            t_in = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2))
            t_out = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2))
            lo, hi = np.maximum(lo, t_in), np.minimum(hi, t_out)
    return hi > lo


def parse_args(argv):
    preset, name, overrides, root = argv[0], argv[0], {}, dataset.DEFAULT_DIR
    rest = iter(argv[1:])
    for arg in rest:
        if arg == "--as":
            name = next(rest)
        elif arg == "--set":
            key, value = next(rest).split("=", 1)
            overrides[key] = yaml.safe_load(value)
        else:
            root = Path(arg)
    return preset, name, overrides, root


def main() -> None:
    preset, name_, overrides, root = parse_args(sys.argv[1:])
    if not replay.HARNESS.is_file():
        sys.exit(f"{replay.HARNESS} not found: run tools/calibration/plugin_replay/build.sh first")
    out = HERE / "build" / f"replay_{name_}"
    params = yaml.safe_load((replay.PRESETS / f"{preset}.yaml").read_text())
    unknown = set(overrides) - set(params)
    if unknown:
        sys.exit(f"--set: {sorted(unknown)} not in {preset}")
    params.update(overrides)
    for sub in ("tracks", "setups", "jobs"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    (out / "params.txt").write_text("".join(f"<{k}>{replay.sdf_value(v)}</{k}>" for k, v in params.items()))

    rng = random.Random(MASTER_SEED)
    runs = [(env, name, dataset.load(name, root)) for env, name in flights(root)]
    pairs = sorted({(g, a) for _, _, exp in runs for g in tag_ids(exp) for a in exp.anchors})
    offsets = [{p: rng.uniform(params["bias_min_cm"], params["bias_max_cm"]) for p in pairs}
               for _ in range(REPLICATES)]
    rooms = [rng.randrange(1, 2**31 - 1) for _ in range(REPLICATES)]
    (out / "offsets.txt").write_text("".join(
        f"{rep} room {rooms[rep]} " + " ".join(f"{g}-{a}:{o[(g, a)]:.3f}" for g, a in pairs) + "\n"
        for rep, o in enumerate(offsets)))

    sim = out / "sim.txt"
    sim.write_text("")
    starts = []
    for env, name, exp in runs:
        for g in tag_ids(exp):
            rows = tag_track(exp, g)
            start, end = rows[0, 0], rows[-1, 0]
            starts.append(f"{name} {g} {start:.4f}\n")
            track = out / "tracks" / f"{name}_t{g}.txt"
            track.write_text("".join(f"{r[0] - start:.4f} " + " ".join(f"{v:.6f}" for v in r[1:]) + "\n"
                                     for r in rows))
            centre = -np.asarray(exp.arms[g], float)
            label = f"{env}-{name}.t{g}"
            jobs = []
            for rep, o in enumerate(offsets):
                setup = out / "setups" / f"{name}_t{g}_r{rep}.txt"
                lines = [f"anchor {a} {x} {y} {z} {o[(g, a)]:.6f}" for a, (x, y, z) in sorted(exp.anchors.items())]
                lines += [f"tag 0 track {track}", f"field_seed {rooms[rep]}",
                          "carrier " + " ".join(f"{v:g}" for v in CARRIER_SIZE_M) + " "
                          + " ".join(f"{v:.5f}" for v in centre)]
                setup.write_text("\n".join(lines) + "\n")
                jobs.append(f"{setup} {rng.randrange(1, 2**31 - 1)} {label}|{rep}")
            job_file = out / "jobs" / f"{name}_t{g}.txt"
            job_file.write_text("\n".join(jobs) + "\n")
            with open(sim, "a") as f:
                subprocess.run([str(replay.HARNESS), str(out / "params.txt"), str(job_file), f"{end - start:.3f}"],
                               stdout=f, stderr=subprocess.DEVNULL, check=True,
                               env={"GZ_PARTITION": f"{name_}_miluv", "PATH": "/usr/bin:/bin"})
            print(f"{label}: {end - start:.1f} s, {REPLICATES} replicates", flush=True)
    (out / "starts.txt").write_text("".join(starts))
    n = sum(1 for line in open(sim) if line.startswith("M "))
    print(f"{n} simulated ranges -> {sim}")


if __name__ == "__main__":
    main()
