"""Loads Case I of Morón et al.'s TIERS dataset: one static pair of ranging nodes.

Dataset: P. Torrico Morón et al., "Benchmarking UWB-Based Infrastructure-Free
Positioning and Multi-Robot Relative Localization: Dataset and
Characterization", IEEE SAS 2023; data at
https://github.com/TIERS/uwb-relative-localization-dataset (MIT licence).
Case I is case_1/final_data.csv, read from DEFAULT_CSV (not in this repo).

Hardware: Qorvo DWM1001-DEV boards (DW1000) with TIERS's ToF firmware,
assumed to be https://github.com/TIERS/dynamic-uwb-firmware (Dynamic/TOF):
channel 5, 64 MHz PRF, 128-symbol preamble, 6.8 Mbps, TX power left at the
chip's default; SS-TWR with the clock drift corrected from the carrier
integrator; the same fixed antenna delays on every unit (not calibrated).

Case I: one node static, the other moved by hand to each distance and
rotated about one axis (yaw, pitch or roll) by 0, 90, 180 or 270 degrees;
0 degrees is both boards facing each other, the same pose in all three
planes. About 100 ranges per setting, at 45 Hz. Distances 1-16 m have
OptiTrack ground truth (the `opti` column); 18-50 m, not in the paper, only
the nominal distance.

The ranges are quantised in 18.76 mm steps: the firmware computes the time of
flight in 32-bit floats, which resolve the ~7e7-tick round trip to 8 ticks
(4 ticks, ~4.69 mm each, of time of flight). The rows are separate
measurements: equal neighbours occur barely more often than chance (21.7 %
against 19.2 %).
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

DEFAULT_CSV = Path.home() / "datasets" / "tiers_uwb" / "final_data.csv"
QUANTUM_M = 0.01876   # range resolution of the firmware's float32 arithmetic


@dataclass
class Range:
    nominal_m: float          # the distance the setting was meant to be
    plane: str                # rotation plane: "yaw", "pitch" or "roll"
    angle_deg: float          # rotation about that plane's axis; 0 = facing
    range_m: float            # the logged range
    opti_m: float | None      # OptiTrack distance (1-16 m only)

    @property
    def true_m(self) -> float:
        """Ground truth: OptiTrack where recorded, else the nominal distance."""
        return self.opti_m if self.opti_m is not None else self.nominal_m

    @property
    def error_m(self) -> float:
        return self.range_m - self.true_m


def load(path: Path = DEFAULT_CSV) -> list[Range]:
    out = []
    with open(path) as f:
        for row in csv.DictReader(f, delimiter=";"):
            opti = row.get("opti")
            out.append(Range(float(row["real"]), row["plane"], float(row["angle"]),
                             float(row["serial"]), float(opti) if opti else None))
    return out
