"""Loads the MILUV dataset's UWB ranges and Vicon poses.

Dataset: M. A. Shalaby, S. S. Ahmed, N. Dahdah, C. C. Cossette, J. Le Ny,
J. R. Forbes, "MILUV: A Multi-UAV Indoor Localization dataset with UWB and
Vision", IJRR; data https://doi.org/10.25452/figshare.plus.28386041.v1
(CC BY 4.0), devkit https://github.com/decargroup/miluv (MIT).

Three Uvify IFO-S quadcopters (ifo001-ifo003) each carry two custom boards
with a DWM1000 (tags 10/11, 20/21, 30/31, about 45 cm apart on opposite
legs), ranging by a variant of DS-TWR to 6 anchors (ids 0-5) and to the
other drones' tags, with Vicon ground truth. Channel, PRF and preamble are
not stated.

Only each experiment's uwb_range.csv, mocap.csv and timeshift.yaml are read,
fetched from the per-experiment zips without the images, in the devkit's
layout: DEFAULT_DIR/data/<experiment>/<robot>/{uwb_range,mocap}.csv. The
devkit's config/uwb/anchors.yaml, config/uwb/tags.yaml and
config/experiments.csv are copied to DEFAULT_DIR/config/.

Conventions (the devkit's preprocess/process_uwb.py):
- timestamp: seconds since the experiment's start, on one clock for UWB and
  Vicon (timeshift.yaml already applied);
- range_raw: the DS-TWR range with the firmware's nominal antenna delays;
  range: with the devkit's calibrated antenna delays and its received-power
  bias curve removed. The validation uses range_raw, as for the other raw
  datasets;
- gt_range: the distance between the two transceivers from Vicon and the tag
  moment arms (tags.yaml, body frame); fpp1, fpp2: first-path power (dBm) of
  messages 1 and 3; std: the devkit's power-based standard deviation;
- a drone-to-drone range appears in both drones' files; it's kept once.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

DEFAULT_DIR = Path.home() / "datasets" / "miluv"
ANCHOR_IDS = range(6)
COLUMNS = ("timestamp", "from_id", "to_id", "range_raw", "range", "gt_range", "fpp1", "fpp2", "std")


@dataclass
class Experiment:
    name: str
    info: dict                  # row of experiments.csv (strings)
    anchors: dict               # anchor id -> (x, y, z), Vicon frame
    arms: dict                  # tag id -> body-frame moment arm
    tracks: dict = field(default_factory=dict)   # robot -> rows (t, x, y, z, qx, qy, qz, qw)
    ranges: np.ndarray = None   # rows in COLUMNS order, sorted by time, duplicates dropped

    @property
    def robots(self):
        return sorted(self.tracks)

    def robot_of(self, tag):
        return f"ifo00{int(tag) // 10}"

    def pose_at(self, robot, t):
        """Position (n, 3) and rotation matrices (n, 3, 3) of a robot at times t."""
        tr = self.tracks[robot]
        pos = np.stack([np.interp(t, tr[:, 0], tr[:, c]) for c in (1, 2, 3)], axis=-1)
        q = np.stack([np.interp(t, tr[:, 0], tr[:, c]) for c in (4, 5, 6, 7)], axis=-1)
        q /= np.linalg.norm(q, axis=-1, keepdims=True)
        return pos, quat_to_matrix(q)

    def position_of(self, node, t):
        """True position (n, 3) of an anchor or tag at times t."""
        t = np.atleast_1d(np.asarray(t, float))
        node = int(node)
        if node in self.anchors:
            return np.repeat(np.asarray(self.anchors[node], float)[None], len(t), axis=0)
        pos, rot = self.pose_at(self.robot_of(node), t)
        return pos + rot @ np.asarray(self.arms[node], float)


def quat_to_matrix(q):
    """Rotation matrices from (x, y, z, w) quaternions, body to Vicon frame."""
    x, y, z, w = (q[..., i] for i in range(4))
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], axis=-1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], axis=-1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], axis=-1),
    ], axis=-2)


def _vec(text):
    return [float(v) for v in text.strip("[] ").split(",")]


def experiments(root: Path = DEFAULT_DIR) -> list:
    """The rows of experiments.csv whose data is present under root/data."""
    with open(root / "config" / "experiments.csv") as f:
        rows = list(csv.DictReader(f))
    return [r for r in rows if (root / "data" / r["experiment"]).is_dir()]


def load(name: str, root: Path = DEFAULT_DIR) -> Experiment:
    info = next(r for r in experiments(root) if r["experiment"] == name)
    anchors_all = yaml.safe_load(open(root / "config" / "anchors.yaml"))
    anchors = {int(k): _vec(v) for k, v in anchors_all[info["anchor_constellation"]].items()}
    arms = {}
    for tags in yaml.safe_load(open(root / "config" / "tags.yaml")).values():
        arms.update({int(k): _vec(v) for k, v in tags.items()})
    exp = Experiment(name=name, info=info, anchors=anchors, arms=arms)

    rows = []
    for robot_dir in sorted((root / "data" / name).glob("ifo00*")):
        with open(robot_dir / "mocap.csv") as f:
            r = csv.reader(f)
            next(r)
            exp.tracks[robot_dir.name] = np.array([[float(v) for v in row] for row in r])
        with open(robot_dir / "uwb_range.csv") as f:
            r = csv.reader(f)
            header = next(r)
            idx = [header.index(c) for c in COLUMNS]
            rows += [[float(row[i]) for i in idx] for row in r]
    data = np.array(rows)
    _, keep = np.unique(data[:, :3], axis=0, return_index=True)   # (t, from, to) once
    data = data[np.sort(keep)]
    exp.ranges = data[np.argsort(data[:, 0], kind="stable")]
    return exp


def column(exp: Experiment, name: str) -> np.ndarray:
    return exp.ranges[:, COLUMNS.index(name)]
