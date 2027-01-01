#!/usr/bin/env python3
"""Runs every (preset, dataset) comparison with one variant of the presets.

A variant (variants.yaml) changes preset values: the driver writes modified
copies of every preset to build/<variant>/presets/ and runs each affected
job's replay and comparison with them (replay.py reads UWB_PRESETS_DIR).
"baseline" is the presets as they are. Jobs whose presets the variant
doesn't change are skipped: their results are the baseline's. Every replay
uses a fixed master seed, so a variant and the baseline see the same random
draws, and their difference is the term's.

Per variant, in build/<variant>/: presets/, figures/<job>/ (compare.figure_path),
logs/<job>.txt (each script's output) and metrics.jsonl (every reported
metric, compare.record), one line per metric, the job added. Replays write to
their usual build folders, so after a variant run those hold the variant's
output. summarize.py reads metrics.jsonl against targets.yaml.

A variant can also name a harness binary (`harness`, relative to this folder;
passed to the replays as UWB_HARNESS), for a term no preset value switches
off, and the jobs to run (`jobs`), since such a variant changes no preset.

Usage (inside the container): python3 run.py VARIANT [--jobs JOB,JOB,...]
Environment: UWB_DATA_DIR, the datasets' folder (default /home/jazzy/datasets).
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
CAL = HERE.parent
PRESETS = CAL.parents[1] / "uwb_gazebo_plugin" / "presets"
DATA = Path(os.environ.get("UWB_DATA_DIR", "/home/jazzy/datasets"))

SANTAMARIA = str(DATA / "santamaria_uwb" / "data.zip")
# (job, dataset, presets it replays, replay command, compare command); commands run in tools/calibration/.
JOBS = [
    ("santamaria-dws1000", "Santamaria", ["dws1000_twr"],
     ["dws1000/06_replay.py", SANTAMARIA], ["dws1000/07_compare.py", SANTAMARIA]),
    ("santamaria-dwm3000evb", "Santamaria", ["dwm3000evb_twr"],
     ["dwm3000evb/03_replay.py", SANTAMARIA], ["dwm3000evb/04_compare.py", SANTAMARIA]),
    ("tiers", "TIERS", ["dwm1001dev_twr"],
     ["dwm1001dev/08_replay.py", str(DATA / "tiers_uwb")], ["dwm1001dev/09_compare.py", str(DATA / "tiers_uwb")]),
    ("pfeiffer", "Pfeiffer", ["lps_twr"],
     ["lps_twr/02_replay.py", str(DATA / "pfeiffer_uwb" / "uwb_dataset.zip")],
     ["lps_twr/03_compare.py", str(DATA / "pfeiffer_uwb" / "uwb_dataset.zip")]),
    ("util-static", "UTIL", ["lps_tdoa"],
     ["lps_tdoa/02_replay_static.py", str(DATA / "util_uwb" / "dataset")],
     ["lps_tdoa/03_compare_static.py", str(DATA / "util_uwb" / "dataset")]),
    ("util-flights", "UTIL", ["lps_tdoa"],
     ["lps_tdoa/04_replay_flights.py", str(DATA / "util_uwb" / "dataset")],
     ["lps_tdoa/05_compare_flights.py", str(DATA / "util_uwb" / "dataset")]),
    ("miluv", "MILUV", ["dwm1000_twr"],
     ["miluv/04_replay.py", "dwm1000_twr", str(DATA / "miluv")],
     ["miluv/05_compare.py", "dwm1000_twr", str(DATA / "miluv")]),
    ("miluv-lps_twr", "MILUV", ["lps_twr"],      # out of sample: lps_twr was fitted on Pfeiffer's flights
     ["miluv/04_replay.py", "lps_twr", str(DATA / "miluv")],
     ["miluv/05_compare.py", "lps_twr", str(DATA / "miluv")]),
    ("eliko", "Eliko", ["eliko_twr"],
     ["eliko/02_replay.py", "eliko_twr"], ["eliko/03_compare.py", "eliko_twr"]),
]


def variant_presets(variant: dict) -> dict:
    """{preset: (values, changed?)} for every preset, with the variant's
    overrides: `set` {key: value} on the presets in `presets` (default all
    that have the key); a value "=key_a,key_b" is the root sum of squares of
    those keys' original values (0 if missing)."""
    out = {}
    targets = variant.get("presets")
    for path in sorted(PRESETS.glob("*.yaml")):
        name = path.stem
        original = yaml.safe_load(path.read_text())
        params = dict(original)
        changed = False
        if targets is None or name in targets:
            for key, value in (variant.get("set") or {}).items():
                if key not in params and targets is None:
                    continue
                if isinstance(value, str) and value.startswith("="):
                    value = math.hypot(*(original.get(k, 0.0) for k in value[1:].split(",")))
                if params.get(key) != value:
                    params[key] = value
                    changed = True
        out[name] = (params, changed)
    return out


def main() -> None:
    args = sys.argv[1:]
    if not args:
        sys.exit(__doc__)
    name = args[0]
    only = set(args[args.index("--jobs") + 1].split(",")) if "--jobs" in args else None
    variants = yaml.safe_load((HERE / "variants.yaml").read_text())
    if name not in variants:
        sys.exit(f"{name} not in variants.yaml ({', '.join(variants)})")
    out = HERE / "build" / name
    for sub in ("presets", "figures", "logs"):
        (out / sub).mkdir(parents=True, exist_ok=True)
    spec = variants[name] or {}
    presets = variant_presets(spec)
    forced = set(spec.get("jobs") or ())
    harness = HERE / spec["harness"] if "harness" in spec else None
    if harness is not None and not harness.is_file():
        sys.exit(f"{harness} not found: build it first (see variants.yaml)")
    for preset, (params, _) in presets.items():
        (out / "presets" / f"{preset}.yaml").write_text(yaml.safe_dump(params, sort_keys=False))

    metrics = out / "metrics.jsonl"
    for job, data, used, replay_cmd, compare_cmd in JOBS:
        if only is not None and job not in only:
            continue
        if name != "baseline" and job not in forced and not any(presets[p][1] for p in used):
            print(f"{job}: unchanged by {name}, skipped", flush=True)
            continue
        part = out / "logs" / f"{job}.jsonl"
        part.unlink(missing_ok=True)
        env = {**os.environ, "UWB_PRESETS_DIR": str(out / "presets"), "UWB_FIGURE_DIR": str(out / "figures" / job),
               "UWB_METRICS_JSON": str(part)}
        if harness is not None:
            env["UWB_HARNESS"] = str(harness)
        start = time.time()
        with open(out / "logs" / f"{job}.txt", "w") as log:
            for cmd in (replay_cmd, compare_cmd):
                log.write(f"$ python3 {' '.join(cmd)}\n"); log.flush()
                done = subprocess.run(["python3", Path(cmd[0]).name, *cmd[1:]], cwd=CAL / Path(cmd[0]).parent,
                                      env=env, stdout=log, stderr=subprocess.STDOUT)
                if done.returncode != 0:
                    print(f"{job}: {cmd[0]} failed (exit {done.returncode}), see {log.name}", flush=True)
                    break
        print(f"{job}: {time.time() - start:.0f} s", flush=True)

    # Gather the jobs' metrics (this run's and, for skipped jobs, none: summarize.py falls back to the baseline).
    with open(metrics, "w") as f:
        for job, data, *_ in JOBS:
            part = out / "logs" / f"{job}.jsonl"
            if part.is_file():
                for line in open(part):
                    f.write(json.dumps({"job": job, "dataset": data, **json.loads(line)}) + "\n")
    print(f"metrics -> {metrics}")


if __name__ == "__main__":
    main()
