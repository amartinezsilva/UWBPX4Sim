#!/usr/bin/env python3
"""Turns a recording of UWB ranges or TDOA values with ground truth into a preset (see README.md).

Checks the recording's ground truth and prints the estimates. With --base and --name it also writes
the preset and a report next to the recording, fitted on its first 70 % and tested on the rest.

Usage: python3 autotune.py RECORDING_FOLDER [--base PRESET --name NEW_NAME] [--test OTHER_FOLDER] [--force]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

import checks
import estimate
import heldout
import preset
import recording

STILL_M = estimate.STILL_M
FIT_SHARE = 0.7
NEEDS = {"pairs": estimate.MIN_PAIRS, "span_db": estimate.MIN_SPAN_DB, "still_s": estimate.MIN_STILL_S, "path_m": estimate.MIN_PATH_M}


def anchors(rec) -> set:
    return set(rec.anchor.tolist()) | set(rec.anchor_a.tolist() if rec.tdoa else [])


def contents(rec) -> dict:
    """How much of what each parameter needs the recording has."""
    links = list(rec.links())
    dist = np.concatenate([np.linalg.norm(rec.line(0.0, a), axis=1) for a in ((rec.anchor, rec.anchor_a) if rec.tdoa else (rec.anchor,))])
    loss = rec.loss_db()
    spans = [np.subtract(*np.percentile(loss[k], [95, 5])) for _, _, k in links]
    # Per second: how far the tag moved relative to the anchor, for the pair that moved most.
    still, path = 0.0, 0.0
    for _, g, k in links:
        a = rec.anchor[k[0]]
        s = np.arange(rec.t[k[0]], rec.t[k[-1]], 1.0)
        step = np.linalg.norm(np.diff(rec.position(g, s) - rec.position(a, s), axis=0), axis=1)
        step = step[np.isfinite(step)]
        still, path = max(still, float(np.sum(step < STILL_M))), max(path, float(step[step >= STILL_M].sum()))
    if rec.tdoa:
        links = anchors(rec)
    return {"pairs": len(links), "span_db": float(np.median(spans)), "still_s": still, "path_m": path,
            "seconds": len(np.unique(rec.t // 1)), "near": dist.min(), "far": dist.max(),
            "rate": rec.rate_hz}


def report(rec, results) -> str:
    c = contents(rec)
    out = [f"{len(rec.t)} {'TDOA values' if rec.tdoa else 'ranges'}, {len(anchors(rec))} anchors, {len(set(rec.tag.tolist()))} tags, {c['seconds']:.0f} s, "
           f"{c['rate']:.1f} Hz per pair, {c['near']:.1f} to {c['far']:.1f} m"]
    out += [f"  {n}" for n in rec.notes]
    out += ["", "What this recording can show:"]
    for name, key, has, need in (
            ("Fixed offsets", "pairs", f"{c['pairs']} {'anchors' if rec.tdoa else 'anchor-tag pairs'}", f"{NEEDS['pairs']}"),
            ("Power bias", "span_db", f"{'the ratio of distances changes' if rec.tdoa else 'distances change'} {10 ** (c['span_db'] / 20):.1f}-fold within a pair",
             f"{10 ** (NEEDS['span_db'] / 20):.0f}-fold"),
            ("Receiver noise", "still_s", f"{c['still_s']:.0f} s standing still", f"{NEEDS['still_s']:.0f} s"),
            ("Multipath, undetected path", "path_m", f"{c['path_m']:.0f} m travelled", f"{NEEDS['path_m']:.0f} m")):
        out.append(f"  {'yes' if c[key] >= NEEDS[key] else 'NO ':3s} {name:27s} {has} (needs {need})")
    out += ["", "Ground truth:"]
    for r in results:
        state = "FAILED" if r.failed else "ok" if r.checked else "-"
        out.append(f"  {state:6s} {r.name:27s} {r.text}" + (f" ({r.size_cm:.1f} cm of the range error)" if r.checked else ""))
    return "\n".join(out)


def table(found, extra) -> str:
    out = ["Estimates (with 90 % intervals):"]
    for e in found:
        if e.value is None:
            text = e.note or "not measurable with this recording"
        elif np.isnan(e.low):
            text = f"{e.value:7.2f}   {e.note}"
        else:
            text = f"{e.value:7.2f}   {e.low:.2f} to {e.high:.2f}" + (f"   ({e.note})" if e.note else "")
        out.append(f"  {e.key:28s} {text}")
    if extra["mean_offset_cm"] is not None:
        out.append(f"  Mean offset of the pairs: {extra['mean_offset_cm']:+.1f} cm at a distance loss of {extra['ref_db']:.1f} dB "
                   "(power_bias_ref_loss_db). Presets leave the mean out: calibrate it on your hardware.")
    return "\n".join(out)


def split(rec):
    """The first FIT_SHARE of the ranges, and the rest."""
    first = np.arange(len(rec.t)) < FIT_SHARE * len(rec.t)
    return [rec.take(k) for k in (first, ~first)]


def write_report(path, name, base_name, fit, params, source, scopes, tested_on, rows, failed) -> None:
    c = contents(fit)
    out = [f"# Preset `{name}`", "", f"Fitted on {len(fit.t)} {'TDOA values' if fit.tdoa else 'ranges'}: {c['seconds']} s, {len(anchors(fit))} anchors, "
           f"{len(set(fit.tag.tolist()))} tags, {c['near']:.1f} to {c['far']:.1f} m, {'TDOA' if fit.tdoa else 'TWR'} in line of sight.", ""]
    if failed:
        out += ["**The ground truth failed a check** (`--force`), so its errors are part of these values:", "",
                *(f"- {r.name}: {r.text}" for r in failed), ""]
    out += ["## Values", "", "| Parameter | Value | From |", "| --- | ---: | --- |"]
    tuned = [k for k in params if source[k] != f"from {base_name}" and k != "path_loss_exponent"]
    kept = [k for k in params if k in TUNABLE and k not in tuned]
    out += [f"| `{k}` | {str(params[k]).lower()} | {source[k][0].upper() + source[k][1:]} |" for k in tuned + kept]
    out += ["", f"Intervals are 90 %. Everything else is `{base_name}`'s, not checked here: "
            + ", ".join(f"`{k}`" for k in params if k not in (*tuned, *kept, "path_loss_exponent") and scopes.get(k, "setup") != "setup") + ".",
            "", "## Test on held-out data", ""]
    if rows:
        out += [f"{tested_on}, replayed through the plugin {heldout.REPLICATES} times: median [5-95 % of the replays]. The closer to "
                "the real value, the better; for W1, the closer to 0. "
                "docs/validation.md (Metrics) says what each one means.",
                "", heldout.table(rows)]
    else:
        out += ["Not done: the replay harness isn't built. Run `bash tools/calibration/plugin_replay/build.sh` on the host and tune again."]
    path.write_text("\n".join(out) + "\n", encoding="utf-8")


TUNABLE = (*estimate.SHAPE, "power_bias_cm_per_db", "bias_min_cm", "bias_max_cm")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("recording", type=Path, help="folder with ranges.csv (TWR) or tdoa.csv (TDOA), and poses.csv")
    ap.add_argument("--base", help="preset closest to your hardware: gives the values the recording can't")
    ap.add_argument("--name", help="name of the new preset")
    ap.add_argument("--test", type=Path, help="another recording to test the preset on, instead of the last 30 %% of this one")
    ap.add_argument("--force", action="store_true", help="go on even if the ground truth fails a check")
    args = ap.parse_args()
    if bool(args.base) != bool(args.name) or (args.test and not args.base):
        ap.error("--base and --name go together, and --test needs both")
    try:
        if args.base:
            base, scopes = preset.load_base(args.base)
            preset.check_name(args.name, args.recording)
        recs = [recording.load(f) for f in (args.recording, args.test) if f]
        if args.base:
            for rec in recs:
                preset.check_mode(base, args.base, rec)
    except (recording.RecordingError, preset.PresetError) as e:
        print(f"Can't go on: {e}", file=sys.stderr)
        return 1
    failed = []
    for folder, rec in zip((args.recording, args.test), recs):
        results = checks.run(rec)
        print((f"{folder}\n" if len(recs) > 1 else "") + report(rec, results) + "\n")
        failed += [r for r in results if r.failed]
    if failed:
        if not args.force:
            print("Stopped: these errors would end up in the preset as UWB noise. Fix the recording, or go on with --force.")
            return 2
        print("Going on because of --force: the estimates will include these errors.\n")
    if not args.base:
        print(table(*estimate.run(recs[0], contents(recs[0]))))
        print("\nTo write a preset, add --base PRESET --name NEW_NAME.")
        return 0

    if args.test:
        (fit, test), tested_on = recs, "Another recording"
    else:
        (fit, test), tested_on = split(recs[0]), "The last 30 % of the recording, not used in the fit"
        print("Fitting on the first 70 % of the recording.")
    has = contents(fit)
    found, extra = estimate.run(fit, has)
    print(table(found, extra))
    params, source = preset.merge(base, args.base, found, extra, fit)
    rows = []
    if heldout.HARNESS.is_file():
        rows = heldout.compare(test, {args.name: params, f"{args.base} (base)": base}, extra["mean_offset_cm"])
        print(f"\n{tested_on}, real against simulated:\n" + heldout.table(rows))
    out = args.recording / f"{args.name}.yaml"
    preset.write(out, params, source, scopes, args.base, extra["mean_offset_cm"])
    write_report(out.with_name(f"{args.name}_report.md"), args.name, args.base, fit, params, source, scopes, tested_on, rows, failed)
    print(f"\nWrote {out} and {args.name}_report.md. To use the preset, copy it to uwb_gazebo_plugin/presets/.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
