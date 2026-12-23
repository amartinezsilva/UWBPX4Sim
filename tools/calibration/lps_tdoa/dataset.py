"""Loads the UTIL dataset's static tests and TDOA2 flights.

Dataset: W. Zhao, A. Goudar, X. Qiao, A. P. Schoellig, "UTIL: An
Ultra-wideband Time-difference-of-arrival Indoor Localization Dataset", IJRR
43(10), 2024; https://github.com/utiasDSL/util-uwb-dataset, release
dataset-v1.0 (dataset.7z), extracted to DEFAULT_ROOT.

Bitcraze Loco Positioning (DWM1000) anchors and a Crazyflie tag, with Vicon
ground truth (and Leica-surveyed anchor antenna centres in the flights).
TDOA d_AB = ||p - a_B|| - ||p - a_A|| (paper Eq. 1 and 4; UTIL's own
visual_tdoa2_csv.py).

Static tests (identification-dataset/), two anchors and a tag, TDOA3 mode,
one minute each, no timestamps:
- los/distTest/distT1-12: anchor 1 at 0.5-6.5 m from the tag;
- los/angleTest/angleT1-12: the angle between the anchors, 180-15 degrees;
- nlos/los-data: the obstacle-free reference for the NLOS tests;
- nlos/anTag/<obstacle>/data1-6: an obstacle on the anchor 1 - tag line, six
  placements each (four markers on its top corners);
- nlos/anAn/<obstacle>: the obstacle between the anchors -- not loaded: it
  blocks the anchors' own link, which the plugin doesn't model.
tdoa12 is d_12 (tdoa21 is the same arrivals, negated). Values are multiples
of one DW1000 tick (15.65 ps, RESOLUTION_M). Rows without a value are other
sensors' and are skipped; times are reconstructed from row order over the
test's minute (STATIC_DURATION_S), so the static rate is approximate.

Flights (flight-dataset/csv-data/constN/), TDOA2 mode only (the plugin's
consecutive pairing): constellations 1-3 trials 1-6 (LOS), constellation 4
trials 1-4 trajectories 1-3: trial 1 without obstacles, 2 one wooden box, 3
one metal box, 4 one metal and three wooden boxes (UTIL's
visual_obs_const4.py; obstacles.py). Left out: constellation 4 trials 5-6
(the paper's two environments with a moving metal cabinet -- inferred: the
paper counts three static and two dynamic cluttered environments besides the
free trial), trial 7 of constellations 3 and 4 (manual flights), and TDOA3.
Each CSV row holds one sample of one or more sensors, each with its own time
column; the tag sits at TAG_OFFSET_M in the body frame (paper Sec. 4.3.3).
"""

from __future__ import annotations

import csv
import re
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

DEFAULT_ROOT = Path.home() / "datasets" / "util_uwb" / "dataset"
RESOLUTION_M = 15.65e-12 * 299792458.0      # one DW1000 tick: 4.692 mm
STATIC_DURATION_S = 60.0
TAG_OFFSET_M = np.array([-0.01245, 0.00127, 0.0908])   # UTIL's visual_tdoa2_csv.py
OBSTACLE_KINDS = ["cardboard", "foam", "plastic", "wooden-shelf", "wooden-cabinet", "metal"]
MATERIAL = {"cardboard": "cardboard", "foam": "foam", "plastic": "plastic",
            "wooden-shelf": "wood", "wooden-cabinet": "wood", "metal": "metal"}
FLIGHT_OBSTACLES = {1: "none", 2: "one wooden box", 3: "one metal box", 4: "one metal and three wooden boxes"}


def num(field: str) -> float:
    """A CSV field as a number; empty fields as NaN."""
    return float(field) if field.strip() else float("nan")


# --- Static tests --------------------------------------------------------------

@dataclass
class StaticTest:
    name: str                   # e.g. "distT5", "los-data", "metal-3"
    group: str                  # "dist", "angle", "los" (the NLOS reference) or "nlos"
    obstacle: str               # "" or one of OBSTACLE_KINDS
    anchors: dict               # {1: xyz, 2: xyz}
    tag: np.ndarray             # xyz
    markers: np.ndarray | None  # the obstacle's four top markers, (4, 3), or None
    tdoa_m: np.ndarray          # d_12 as logged, in row order
    t_s: np.ndarray             # reconstructed times (row order over STATIC_DURATION_S)
    snr: np.ndarray             # snr_an1, snr_an2 (columns), the tag's first-path SNR from each anchor
    power_dif: np.ndarray       # power_dif_an1, power_dif_an2 (dB), total minus first-path power

    @property
    def truth_m(self) -> float:
        return float(np.linalg.norm(self.tag - self.anchors[2]) - np.linalg.norm(self.tag - self.anchors[1]))

    @property
    def errors_cm(self) -> np.ndarray:
        return 100.0 * (self.tdoa_m - self.truth_m)


def read_pose(path: Path) -> dict:
    out = {}
    for line in path.read_text().splitlines():
        parts = line.split(",")
        if len(parts) >= 4:
            out[parts[0]] = np.array([float(x) for x in parts[1:]])
    return out


def _static(directory: Path, stem: str, name: str, group: str, obstacle: str = "") -> StaticTest:
    pose = read_pose(directory / f"{stem}_pose.txt")
    rows = list(csv.DictReader(open(directory / f"{stem}_data.csv")))
    n_rows = len(rows)
    keep = [i for i, r in enumerate(rows) if r["tdoa12"].strip()]
    t = np.array(keep, float) * STATIC_DURATION_S / n_rows
    markers = np.array([pose[f"obs_m{k}"] for k in range(1, 5)]) if "obs_m1" in pose else None
    return StaticTest(
        name, group, obstacle, {1: pose["an1_p"], 2: pose["an2_p"]}, pose["tag_p"], markers,
        np.array([num(rows[i]["tdoa12"]) for i in keep]), t,
        np.array([[num(rows[i]["snr_an1"]), num(rows[i]["snr_an2"])] for i in keep]),
        np.array([[num(rows[i]["power_dif_an1"]), num(rows[i]["power_dif_an2"])] for i in keep]))


def load_static(root: Path = DEFAULT_ROOT) -> list[StaticTest]:
    ident = root / "identification-dataset"
    tests = []
    for kind, group in (("distTest", "dist"), ("angleTest", "angle")):
        prefix = kind.replace("Test", "T")
        for i in range(1, 13):
            stem = f"{prefix}{i}"
            tests.append(_static(ident / "los" / kind / stem, stem, stem, group))
    tests.append(_static(ident / "nlos" / "los-data", "los-data", "los-data", "los"))
    for kind in OBSTACLE_KINDS:
        for i in range(1, 7):
            d = ident / "nlos" / "anTag" / kind / f"data{i}"
            tests.append(_static(d, f"{kind}-anTag-data{i}", f"{kind}-{i}", "nlos", kind))
    return tests


# --- Flights -------------------------------------------------------------------

@dataclass
class Flight:
    name: str                   # file stem, e.g. "const4-trial2-tdoa2-traj1"
    constellation: int
    trial: int
    trajectory: int             # 1-3 in constellation 4; 0 elsewhere (one flight per trial)
    obstacles: str              # FLIGHT_OBSTACLES[trial] in constellation 4, "none" elsewhere
    anchors: dict               # {id: xyz}, surveyed antenna centres
    track: np.ndarray           # rows (t s, x, y, z): the tag (antenna), from Vicon
    speed: np.ndarray           # rows (t s, m/s) of the tag, from the track
    tdoa: dict = field(default_factory=dict)   # (A, B) -> rows (t s, d_AB m)
    attitude: np.ndarray | None = None          # rows (t s, qx, qy, qz, qw), body from Vicon

    def tag_at(self, t):
        return np.stack([np.interp(t, self.track[:, 0], self.track[:, c]) for c in (1, 2, 3)], axis=-1)

    def truth_m(self, pair, t):
        p = self.tag_at(t)
        a, b = pair
        return np.linalg.norm(p - self.anchors[b], axis=1) - np.linalg.norm(p - self.anchors[a], axis=1)


def survey(root: Path, constellation: int) -> dict:
    out = {}
    path = root / "flight-dataset" / "survey-results" / f"anchor_const{constellation}_survey.txt"
    for line in path.read_text().splitlines():
        if m := re.match(r"an(\d+)_p,(.+)$", line):
            out[int(m[1])] = np.array([float(x) for x in m[2].split(",")])
    return out


def rotate(q_xyzw: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotates v by each unit quaternion (rows x, y, z, w)."""
    x, y, z, w = q_xyzw.T
    u = np.column_stack([x, y, z])
    t = 2.0 * np.cross(u, v)
    return v + w[:, None] * t + np.cross(u, t)


def flight_names(root: Path = DEFAULT_ROOT) -> list[str]:
    names = []
    for c in (1, 2, 3):
        names += [f"const{c}-trial{t}-tdoa2" for t in range(1, 7)]
    names += [f"const4-trial{t}-tdoa2-traj{j}" for t in range(1, 5) for j in (1, 2, 3)]
    return names


def load_flight(name: str, root: Path = DEFAULT_ROOT) -> Flight:
    m = re.match(r"const(\d)-trial(\d)-tdoa2(?:-traj(\d)|-manual\d)?$", name)   # manual: trial 7
    constellation, trial, trajectory = int(m[1]), int(m[2]), int(m[3] or 0)
    path = root / "flight-dataset" / "csv-data" / f"const{constellation}" / f"{name}.csv"
    with open(path) as f:
        header = f.readline().strip().split(",")
    data = np.genfromtxt(path, delimiter=",", skip_header=1)
    col = {h: data[:, i] for i, h in enumerate(header)}

    pose_ok = np.isfinite(col["t_pose"])
    q = np.column_stack([col[k][pose_ok] for k in ("pose_qx", "pose_qy", "pose_qz", "pose_qw")])
    q /= np.linalg.norm(q, axis=1, keepdims=True)
    body = np.column_stack([col[k][pose_ok] for k in ("pose_x", "pose_y", "pose_z")])
    tag = body + rotate(q, TAG_OFFSET_M)
    t_pose = col["t_pose"][pose_ok]
    order = np.argsort(t_pose)
    track = np.column_stack([t_pose[order], tag[order]])
    speed = _speed(track)

    flight = Flight(name, constellation, trial, trajectory,
                    FLIGHT_OBSTACLES.get(trial, "not listed") if constellation == 4 else "none",
                    survey(root, constellation), track, speed)
    flight.attitude = np.column_stack([t_pose[order], q[order]])
    ok = np.isfinite(col["t_tdoa"])
    t, a, b, v = (col[k][ok] for k in ("t_tdoa", "idA", "idB", "tdoa_meas"))
    for pair in sorted(set(zip(a.astype(int), b.astype(int)))):
        sel = (a == pair[0]) & (b == pair[1])
        rows = np.column_stack([t[sel], v[sel]])
        flight.tdoa[pair] = rows[np.argsort(rows[:, 0])]
    return flight


def _speed(track: np.ndarray, window_s: float = 0.1) -> np.ndarray:
    """Speed from positions window_s apart (central difference)."""
    t = track[:, 0]
    lo = np.interp(t - window_s / 2, t, np.arange(len(t)))
    hi = np.interp(t + window_s / 2, t, np.arange(len(t)))
    i0, i1 = np.floor(lo).astype(int), np.ceil(hi).astype(int)
    dt = np.maximum(t[i1] - t[i0], 1e-9)
    return np.column_stack([t, np.linalg.norm(track[i1, 1:] - track[i0, 1:], axis=1) / dt])
