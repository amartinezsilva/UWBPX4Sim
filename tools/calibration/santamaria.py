"""Shared access to Santamaria-Pedrón et al.'s DW1000/DW3000 dataset.

Dataset: "Reproducible Package for 'Performance Evaluation of UWB in Indoor
Environments: CIR and Coverage Analysis'", v1.1, Zenodo record 22690295
(https://doi.org/10.5281/zenodo.21099647), CC BY 4.0. Read straight from its
data.zip, never extracted. Used by the dws1000 (DW1000) and dwm3000evb (DW3000)
calibrations: same lab and corridor, same points, same log format.

Each log line is one DS-TWR exchange: the tag sends the poll (t1) and the
final (t5) and receives the response (t4); the anchor receives the poll (t2)
and the final (t6) and sends the response (t3). t1, t4, t5 are tag-clock
timestamps, t2, t3, t6 anchor-clock ones. Both chips count time on a 40-bit
counter at 128 x 499.2 MHz (~15.65 ps per tick).
"""

from __future__ import annotations

import csv
import io
import json
import math
import re
import zipfile
from datetime import datetime
from pathlib import Path

DEFAULT_ZIP = Path.home() / "datasets" / "santamaria_uwb" / "data.zip"

TICK_S = 1.0 / (128 * 499.2e6)
WRAP = 1 << 40
C = 299_792_458.0

# All transceivers on tripods at 1.5 m (dataset author). anchors.csv gives lab
# anchor 2 a height of "1.", taken as a typo for 1.5.
HEIGHT_M = 1.5

FOLDERS = ("calibration_anc0", "calibration_anchors", "lab", "corridor")


def wall_s(r: dict) -> float:
    """An exchange's logged wall-clock time, s ("ts": "YYYYmmdd_HHMMSS.ffffff")."""
    return datetime.strptime(r["ts"], "%Y%m%d_%H%M%S.%f").timestamp()


def span(a: int, b: int) -> int:
    """b - a on the 40-bit counter, across a wrap."""
    return (b - a) % WRAP


def ds_twr_range_m(r: dict) -> float:
    """Asymmetric DS-TWR (APS013): ToF = (Ra Rb - Da Db) / (Ra + Rb + Da + Db)."""
    ra = span(r["t1"], r["t4"])  # tag: poll sent -> response received
    db = span(r["t2"], r["t3"])  # anchor: poll received -> response sent
    rb = span(r["t3"], r["t6"])  # anchor: response sent -> final received
    da = span(r["t4"], r["t5"])  # tag: response received -> final sent
    tof_ticks = (ra * rb - da * db) / (ra + rb + da + db)
    return tof_ticks * TICK_S * C


def _read_csv(z: zipfile.ZipFile, name: str) -> list[dict]:
    return list(csv.DictReader(io.StringIO(z.read(name).decode())))


class Geometry:
    """Ground truth: the true distance of any point-anchor pair."""

    def __init__(self, z: zipfile.ZipFile):
        self.anchors = {
            (row["scenario"], int(row["id"])): (float(row["x"]), float(row["y"]))
            for row in _read_csv(z, "data/GroundTruth/anchors.csv")
        }
        self.points = {row["id"]: (float(row["x"]), float(row["y"]))
                       for row in _read_csv(z, "data/GroundTruth/points.csv")}

    def true_m(self, folder: str, point: str, anchor: int) -> float:
        if folder.startswith("calibration"):
            # Face to face at the distance in the file name, e.g. "A0_2.0m".
            return float(re.search(r"_([\d.]+)m$", point).group(1))
        ax, ay = self.anchors[(folder, anchor)]
        px, py = self.points[point]
        return math.hypot(px - ax, py - ay)  # same height: horizontal distance


SKIPPED = {"lines": 0}  # malformed log lines skipped by read_log, over all files read


def read_log(z: zipfile.ZipFile, name: str) -> list[dict]:
    """A log's exchanges, in logged (time) order. Some DW3000 log lines are
    malformed (cut or merged serial output) and are skipped, and counted."""
    rows = []
    for line in z.read(name).decode(errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            SKIPPED["lines"] += 1
    return rows


def log_files(z: zipfile.ZipFile, chip: str) -> list[tuple[str, str, str]]:
    """Every log of `chip` ("dw1000" or "dw3000") as (folder, zip member name,
    point id), empty ones included."""
    out = []
    for name in sorted(z.namelist()):
        m = re.match(rf"data/{chip}/([^/]+)/serial_\d+_\d+_id(.+)\.txt$", name)
        if m and m.group(1) in FOLDERS:
            out.append((m.group(1), name, m.group(2)))
    return out
