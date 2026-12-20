"""Loads the DW1000 part of Santamaria-Pedrón et al.'s dataset as ranges.

The dataset, its log format and its geometry are described in
tools/calibration/santamaria.py, shared with the dwm3000evb calibration.

Hardware (from the dataset author): Qorvo DWS1000 shield (DW1000, integrated
antenna) driven by an ESP32; channel 5, 64 MHz PRF, 128-symbol preamble,
6.8 Mbps, TX power 0x85858585 (EU maximum), dynamic power control off. Tag
and anchors on tripods at 1.5 m, static, line of sight. Ranges are the logged
DS-TWR timestamps.
"""

from __future__ import annotations

import json
import sys
import zipfile
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import santamaria  # noqa: E402
from santamaria import (  # noqa: E402,F401  (re-exported for the step scripts)
    C, DEFAULT_ZIP, FOLDERS, HEIGHT_M, TICK_S, WRAP, Geometry, ds_twr_range_m)

CHIP = "dw1000"


@dataclass
class Exchange:
    folder: str
    file: str
    point: str        # ground-truth point id, or e.g. "A0_2.0m" for calibration files
    anchor: int
    num: int          # round number: each round, the tag polls every anchor once
    true_m: float
    range_m: float
    rx_pwr: float     # received power estimate (dBm)
    fp_pwr: float     # first-path power estimate (dBm)
    temp: float
    t_s: float = float("nan")   # logged wall-clock time

    @property
    def error_m(self) -> float:
        return self.range_m - self.true_m


def log_files(z: zipfile.ZipFile) -> list[tuple[str, str, str]]:
    """Every DW1000 log as (folder, zip member name, point id), empty ones included."""
    return santamaria.log_files(z, CHIP)


def load(zip_path: Path = DEFAULT_ZIP) -> list[Exchange]:
    z = zipfile.ZipFile(zip_path)
    geo = Geometry(z)
    out: list[Exchange] = []
    for folder, name, point in log_files(z):
        for line in z.read(name).decode(errors="replace").splitlines():
            if not line.strip():
                continue
            r = json.loads(line)
            anchor = int(r["Anc"])
            out.append(Exchange(folder, Path(name).name, point, anchor, int(r["Num"]),
                                geo.true_m(folder, point, anchor), ds_twr_range_m(r),
                                float(r["rx_pwr"]), float(r["fp_pwr"]), float(r["temp"]),
                                santamaria.wall_s(r)))
    return out
