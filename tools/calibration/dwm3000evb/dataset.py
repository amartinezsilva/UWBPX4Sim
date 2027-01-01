"""Loads the DW3000 part of Santamaria-Pedrón et al.'s dataset as ranges.

The dataset, its log format and its geometry are described in
tools/calibration/santamaria.py, shared with the dws1000 calibration.

Hardware (from the dataset author): Qorvo DWM3000EVB (DW3000, integrated
antenna) driven by an ESP32; channel 5, 64 MHz PRF, 128-symbol preamble,
6.8 Mbps, STS off, TX power 0xFEFEFEFE (EU maximum), dynamic power control
off. Tag and anchors on tripods at 1.5 m, static, line of sight.

Ranges are rebuilt. A firmware bug wrote t6 one byte early, over part of t3,
so the logged DS-TWR is corrupted; t1, t2 and t4 are intact. Each range is
drift-corrected SS-TWR,
    ToF = (Ra - Db / k) / 2,  Ra = t4 - t1 (tag clock), Db = t3 - t2 (anchor clock),
with k the anchor-to-tag clock ratio, measured as the slope of t2 against t1
over the 21 nearest exchanges with the same anchor (timestamps unwrapped with
the wall clock). Exchanges reading more than 50 cm short of the true distance
are physically impossible and marked as corrupted.

Recovered from the 2026-11-18 calibration of dwm3000evb_twr, unchanged.
"""

from __future__ import annotations

import sys
import zipfile
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import santamaria  # noqa: E402
from santamaria import (  # noqa: E402,F401  (re-exported for the step scripts)
    C, DEFAULT_ZIP, FOLDERS, HEIGHT_M, SKIPPED, TICK_S, WRAP, Geometry, read_log, span)

CHIP = "dw3000"
TICKS_PER_S = 1.0 / TICK_S
HALF_WINDOW = 10           # exchanges on each side for the clock ratio
CORRUPT_SHORT_M = 0.5      # more than this short of the true distance: corrupted


@dataclass
class Exchange:
    folder: str
    file: str
    point: str        # ground-truth point id, or e.g. "A0_2.0m" for calibration files
    anchor: int
    num: int          # round number: each round, the tag polls every anchor once
    true_m: float
    range_m: float    # rebuilt SS-TWR
    corrupt: bool     # more than 50 cm short: excluded from every fit
    rx_pwr: float
    fp_pwr: float     # under-read at strong signals (firmware bug); not used
    temp: float
    t_s: float = float("nan")   # logged wall-clock time

    @property
    def error_m(self) -> float:
        return self.range_m - self.true_m


def _wall_s(r: dict) -> float:
    return santamaria.wall_s(r)


def _unwrap(rows: list[dict], key: str) -> list[int]:
    """A 40-bit timestamp series, unwrapped with the wall clock counting the wraps."""
    out = [rows[0][key]]
    for prev, r in zip(rows, rows[1:]):
        expected = (_wall_s(r) - _wall_s(prev)) * TICKS_PER_S
        raw = span(prev[key], r[key])
        out.append(out[-1] + raw + round((expected - raw) / WRAP) * WRAP)
    return out


def rebuilt_ranges_m(rows: list[dict]) -> list[float]:
    """Drift-corrected SS-TWR ranges for one anchor's exchanges, in time order."""
    if len(rows) < 3:
        return []
    t1, t2 = _unwrap(rows, "t1"), _unwrap(rows, "t2")
    out = []
    for i, r in enumerate(rows):
        lo, hi = max(0, i - HALF_WINDOW), min(len(rows) - 1, i + HALF_WINDOW)
        k = (t2[hi] - t2[lo]) / (t1[hi] - t1[lo])
        tof_ticks = (span(r["t1"], r["t4"]) - span(r["t2"], r["t3"]) / k) / 2
        out.append(tof_ticks * TICK_S * C)
    return out


def log_files(z: zipfile.ZipFile) -> list[tuple[str, str, str]]:
    """Every DW3000 log as (folder, zip member name, point id), empty ones included."""
    return santamaria.log_files(z, CHIP)


def load(zip_path: Path = DEFAULT_ZIP) -> list[Exchange]:
    z = zipfile.ZipFile(zip_path)
    geo = Geometry(z)
    out: list[Exchange] = []
    for folder, name, point in log_files(z):
        rows = read_log(z, name)
        for anchor in sorted({int(r["Anc"]) for r in rows}):
            mine = [r for r in rows if int(r["Anc"]) == anchor]   # logged in time order
            true_m = geo.true_m(folder, point, anchor)
            for r, range_m in zip(mine, rebuilt_ranges_m(mine)):
                out.append(Exchange(folder, Path(name).name, point, anchor, int(r["Num"]), true_m,
                                    range_m, range_m < true_m - CORRUPT_SHORT_M,
                                    float(r["rx_pwr"]), float(r["fp_pwr"]), float(r["temp"]),
                                    santamaria.wall_s(r)))
    return out
