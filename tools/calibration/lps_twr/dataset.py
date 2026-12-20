"""Loads the TWR flights of Pfeiffer et al.'s dataset as ranges and a tag path.

Dataset: S. Pfeiffer, C. de Wagter, G. C. H. E. de Croon, "A Computationally
Efficient Moving Horizon Estimator for Ultra-Wideband Localization on Small
Quadrotors", IEEE RA-L 2021; data https://doi.org/10.4121/14827680 (CC0),
the single file "UWB dataset.zip", read without extracting from DEFAULT_ZIP.

A Crazyflie 2.1 with Bitcraze's Loco Positioning deck (DW1000, channel 2)
flies in TU Delft's Cyberzoo, ranging by TWR to 8 anchors
(anchor_positions.yaml), with OptiTrack ground truth. 12 flights, two per
trajectory; each log is 100 Hz rows of timeTick (ms), IMU, twr0-twr7 (m) and
otX/otY/otZ (m).

Conventions, from the 2026-11 calibration of lps_twr:
- a new range is a row where twr<i> changes: the log repeats the last value
  between ranges, so failed attempts can't be counted;
- a range reaches the log LAG_S after OptiTrack's sample of the same moment
  (215 ms; 205-235 ms in every flight, 01_check.py): the tag's true position
  for a range logged at t is OptiTrack's at t - LAG_S;
- only the flying part counts: OptiTrack z above FLYING_Z_M;
- the first flight of each trajectory was used to fit the preset; the second
  is held out.
"""

from __future__ import annotations

import csv
import io
import re
import zipfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

DEFAULT_ZIP = Path.home() / "datasets" / "pfeiffer_uwb" / "uwb_dataset.zip"
LAG_S = 0.215
FLYING_Z_M = 0.3
ANCHORS = range(8)


@dataclass
class Flight:
    name: str                   # file stem, e.g. "2021-02-12_09:41:16_twr_triangle"
    trajectory: str             # triangle, octagon, hourglass, random, star, square
    held_out: bool              # False for the first flight of its trajectory (used to fit)
    track: np.ndarray           # OptiTrack, rows (t s, x, y, z), time-shifted by +LAG_S onto the ranges' clock
    ranges: dict = field(default_factory=dict)   # anchor -> rows (t s, range m), new ranges only

    def tag_at(self, t):
        """The tag's true position at UWB times t (s), interpolated."""
        return np.stack([np.interp(t, self.track[:, 0], self.track[:, c]) for c in (1, 2, 3)], axis=-1)

    def flying(self, t):
        return self.tag_at(t)[..., 2] > FLYING_Z_M


def anchor_positions(z: zipfile.ZipFile) -> dict:
    """{anchor: (x, y, z)} from anchor_positions.yaml (a plain two-level layout)."""
    text = z.read("UWB dataset/anchor_positions.yaml").decode()
    out, current = {}, None
    for line in text.splitlines():
        if m := re.match(r"^(\d+):\s*$", line):
            current = int(m[1]); out[current] = {}
        elif m := re.match(r"^\s+([xyz]):\s*([-\d.eE]+)", line):
            out[current][m[1]] = float(m[2])
    return {a: (v["x"], v["y"], v["z"]) for a, v in out.items()}


def num(field: str) -> float:
    """A CSV field as a number; empty fields (missing samples) as NaN."""
    return float(field) if field.strip() else float("nan")


def load(zip_path: Path = DEFAULT_ZIP, lag_s: float = LAG_S) -> tuple[list[Flight], dict]:
    z = zipfile.ZipFile(zip_path)
    anchors = anchor_positions(z)
    names = sorted(n for n in z.namelist() if re.match(r"UWB dataset/twr/.+\.csv$", n))
    seen = set()
    flights = []
    for name in names:                      # sorted by time: the first of each trajectory comes first
        stem = Path(name).stem
        trajectory = stem.rsplit("_", 1)[1]
        rows = list(csv.DictReader(io.StringIO(z.read(name).decode()), skipinitialspace=True))
        t = np.array([num(r["timeTick"]) for r in rows]) / 1000.0
        ot = np.array([[num(r["otX"]), num(r["otY"]), num(r["otZ"])] for r in rows])
        valid = np.all(np.isfinite(ot), axis=1) & np.any(ot != 0, axis=1)   # empty, or 0 before OptiTrack starts
        track = np.column_stack([t[valid] + lag_s, ot[valid]])
        flight = Flight(stem, trajectory, trajectory in seen, track)
        seen.add(trajectory)
        for a in ANCHORS:
            v = np.array([num(r[f"twr{a}"]) for r in rows])
            v = np.where(np.isfinite(v), v, 0.0)        # empty fields: no range
            new = np.r_[False, np.diff(v) != 0] & (v > 0)
            flight.ranges[a] = np.column_stack([t[new], v[new]])
        flights.append(flight)
    return flights, anchors
