#!/usr/bin/env python3
"""A variant's targets against the baseline (run.py's metrics.jsonl).

For each term in targets.yaml whose variant is given (or every term with
results), every target metric in its jobs: real value, baseline simulated
median [5-95 % over replicates], the variant's median, and a verdict:
- distances (W1, KS; lower is better): "worse" if the variant's median is
  above the baseline's 95th percentile, "better" if below its 5th;
- other metrics (compared with the real value): "worse" or "better" if the
  variant's median is outside the baseline's 5-95 % range and further from
  or closer to the real value;
- "within" otherwise; "n/a" without a baseline range or real value.
A term is significant if any target is "worse" (docs/validation.md, Metrics;
decision log, "Model simplification round"). Jobs a variant didn't change
read the baseline's values. Writes build/<variant>/summary.csv too.

Usage: python3 summarize.py VARIANT [VARIANT ...]   (or "all")
Runs on the host or in the container (no numpy needed).
"""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent


def load(variant):
    path = HERE / "build" / variant / "metrics.jsonl"
    if not path.is_file():
        return None
    return {(r["job"], r["call"], r["group"], r["metric"]): r for r in map(json.loads, open(path))}


def matches(metric, names):
    return any(metric == n or (n.endswith((" ", "-")) and metric.startswith(n)) for n in names)


def verdict(metric, real, base, var):
    b, lo, hi, v = base["sim"], base["sim_lo"], base["sim_hi"], var["sim"]
    if v is None or b is None or lo is None or hi is None:
        return "n/a"
    if "W1" in metric or "KS" in metric:
        return "worse" if v > hi else "better" if v < lo else "within"
    if real is None:
        return "n/a"
    if lo <= v <= hi:
        return "within"
    return "worse" if abs(v - real) > abs(b - real) else "better"


def summarize(term, spec, base):
    var = load(spec["variant"])
    if var is None:
        print(f"\n{term}: no results for {spec['variant']} (run.py {spec['variant']})")
        return None
    rows = []
    for key, b in sorted(base.items()):
        job, call, group, metric = key
        if job not in spec["jobs"] or not matches(metric, spec["metrics"]):
            continue
        v = var.get(key, b)                       # job not rerun: unchanged
        rows.append((job, call, group, metric, b["real"], b["sim"], b["sim_lo"], b["sim_hi"], v["sim"],
                     verdict(metric, b["real"], b, v)))
    worse = [r for r in rows if r[-1] == "worse"]
    print(f"\n=== {term} ({spec['variant']}): {'SIGNIFICANT' if worse else 'not significant'} "
          f"({len(worse)} of {len(rows)} targets worse, "
          f"{sum(r[-1] == 'better' for r in rows)} better)")
    f = lambda x: "-" if x is None else f"{x:.3g}"  # noqa: E731
    for r in rows:
        if r[-1] in ("worse", "better"):
            print(f"  {r[-1]:<6} {r[0]:<22} {r[1][:24]:<24} {r[2][:14]:<14} {r[3]:<26} "
                  f"real {f(r[4]):>7}  base {f(r[5]):>7} [{f(r[6])}, {f(r[7])}]  off {f(r[8]):>7}")
    out = HERE / "build" / spec["variant"] / "summary.csv"
    with open(out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["job", "call", "group", "metric", "real", "base", "base_lo", "base_hi", "variant", "verdict"])
        w.writerows(rows)
    return bool(worse)


def main() -> None:
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    base = load("baseline")
    if base is None:
        sys.exit("no baseline results: run.py baseline first")
    targets = yaml.safe_load((HERE / "targets.yaml").read_text())
    wanted = sys.argv[1:]
    verdicts = {}
    for term, spec in targets.items():
        if "all" in wanted or spec["variant"] in wanted or term in wanted:
            verdicts[term] = summarize(term, spec, base)
    print("\nTerm             significant")
    for term, v in verdicts.items():
        print(f"  {term:<16} {'-' if v is None else 'yes' if v else 'no'}")


if __name__ == "__main__":
    main()
