"""Loader for the Eliko dataset (experiment1_gt_v2, ICRA 2026's real-world run).

A UGV (ARCO) carries 4 Eliko KIO anchors and a DJI Matrice 210 carries 2
tags; both robots move through an outdoor-indoor site for 3 min 46 s.
Published with the paper "Radio-based Multi-Robot Odometry and Relative
Localization" (ICRA 2026; Harvard Dataverse doi:10.7910/DVN/KNKWMJ,
CC BY-SA 4.0), as the ROS 2 bag experiment1_gt_v2 inside
mr_radio_dataset.tar.gz (MD5 0f6512ecd2547814208b914ceebec6c6).

Read here (topic filter, cached to build/cache.npz on first use):
- /eliko/Distances (eliko_messages/DistancesList): every range, as
  (anchor serial, tag serial, distance in cm), stamped in the header. The
  per-pair /eliko/Distance/A.../T... topics (std_msgs/Int32, no header)
  carry the same values and aren't used.
- /dll_node_arco/pose_estimation, /dll_node/pose_estimation: the ground
  truth, DLL LiDAR localisation of the UGV and the UAV in the map frame
  (geometry_msgs/PoseWithCovarianceStamped), about 10 Hz. Not motion
  capture: its own error adds to the ranges' (see 01_check.py).
- /dji_sdk/height_above_takeoff, /dji_sdk/flight_status: the UAV's
  flight phase.

Layout: the antennas' positions in each robot's body frame, from
mr-radio-localization's uwb_localization/config/params_dataset.yaml (the
offsets the authors' own ground-truth ranges use): ANCHORS on the UGV,
TAGS on the UAV.

Conventions: times in seconds on the header clock; positions in metres in
the map frame; quaternions x y z w, body to map; errors in cm.
Runs inside the container (ROS 2 Jazzy, with eliko_messages built).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_BAG = Path("/home/jazzy/datasets/eliko_uwb/experiment1_gt_v2")
CACHE = HERE / "build" / "cache.npz"

ANCHORS = {"0x0009D6": (-0.32, 0.30, 0.875), "0x0009E5": (0.32, -0.30, 0.875),
           "0x0016FA": (0.32, 0.30, 0.33), "0x0016CF": (-0.32, -0.30, 0.33)}
TAGS = {"0x001155": (-0.24, -0.24, -0.06), "0x001397": (0.24, 0.24, -0.06)}

TOPICS = {"ranges": "/eliko/Distances", "ugv": "/dll_node_arco/pose_estimation", "uav": "/dll_node/pose_estimation",
          "height": "/dji_sdk/height_above_takeoff", "status": "/dji_sdk/flight_status"}


def _stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def _read_bag(bag: Path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(TOPICS.values())))
    by_topic = {v: k for k, v in TOPICS.items()}
    ranges, poses, height, status = [], {"ugv": [], "uav": []}, [], []
    while reader.has_next():
        topic, data, t_bag = reader.read_next()
        kind = by_topic[topic]
        msg = deserialize_message(data, get_message(types[topic]))
        if kind == "ranges":
            t = _stamp(msg.header)
            for d in msg.anchor_distances:
                ranges.append((t, t_bag * 1e-9, d.anchor_sn, d.tag_sn, d.distance))
        elif kind in poses:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            cov = np.asarray(msg.pose.covariance)
            poses[kind].append((_stamp(msg.header), p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                cov[0], cov[7], cov[14]))
        elif kind == "height":
            height.append((t_bag * 1e-9, msg.data))
        else:
            status.append((t_bag * 1e-9, msg.data))
    r = np.array(ranges, dtype=object)
    return {"t": r[:, 0].astype(float), "t_bag": r[:, 1].astype(float), "anchor": r[:, 2].astype(str),
            "tag": r[:, 3].astype(str), "range_cm": r[:, 4].astype(float),
            "ugv": np.array(poses["ugv"]), "uav": np.array(poses["uav"]),
            "height": np.array(height), "status": np.array(status)}


def quat_to_matrix(q):
    """Rotation matrices (n, 3, 3), body to map, from quaternions (n, 4) x y z w."""
    x, y, z, w = (q[:, i] for i in range(4))
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


@dataclass
class Run:
    t: np.ndarray            # range stamps (s, header clock)
    t_bag: np.ndarray        # range arrival (s, bag clock)
    anchor: np.ndarray       # anchor serial per range
    tag: np.ndarray          # tag serial per range
    range_cm: np.ndarray
    ugv: np.ndarray          # rows t x y z qx qy qz qw var_x var_y var_z
    uav: np.ndarray
    height: np.ndarray       # rows t_bag, height above take-off (m)
    status: np.ndarray       # rows t_bag, DJI flight status

    def pose_at(self, robot, t):
        """Position (n, 3) and rotation (n, 3, 3) of 'ugv' or 'uav' at times t (linear, quaternion lerp)."""
        tr = getattr(self, robot)
        t = np.atleast_1d(np.asarray(t, float))
        pos = np.stack([np.interp(t, tr[:, 0], tr[:, c]) for c in (1, 2, 3)], -1)
        q = tr[:, 4:8].copy()
        flip = np.r_[False, np.sum(q[1:] * q[:-1], 1) < 0]       # keep consecutive quaternions on one side
        q[np.cumsum(flip) % 2 == 1] *= -1
        qi = np.stack([np.interp(t, tr[:, 0], q[:, c]) for c in range(4)], -1)
        qi /= np.linalg.norm(qi, axis=1, keepdims=True)
        return pos, quat_to_matrix(qi)

    def position_of(self, node, t):
        """Map-frame position (n, 3) of an anchor (on the UGV) or a tag (on the UAV) at times t."""
        robot, arm = ("ugv", ANCHORS[node]) if node in ANCHORS else ("uav", TAGS[node])
        pos, rot = self.pose_at(robot, t)
        return pos + rot @ np.asarray(arm, float)

    def true_range_cm(self, mask=None, shift_s=0.0):
        """True anchor-tag distance (cm) at each range's stamp (optionally shifted)."""
        idx = np.flatnonzero(np.ones(len(self.t), bool) if mask is None else mask)
        out = np.empty(len(idx))
        for a in np.unique(self.anchor[idx]):
            for g in np.unique(self.tag[idx]):
                k = idx[(self.anchor[idx] == a) & (self.tag[idx] == g)]
                if len(k):
                    tt = self.t[k] + shift_s
                    d = np.linalg.norm(self.position_of(a, tt) - self.position_of(g, tt), axis=1)
                    out[np.searchsorted(idx, k)] = 100 * d
        return out


def load(bag: Path = DEFAULT_BAG, refresh: bool = False) -> Run:
    if CACHE.is_file() and not refresh:
        z = np.load(CACHE, allow_pickle=False)
        return Run(**{k: z[k] for k in z.files})
    data = _read_bag(bag)
    CACHE.parent.mkdir(parents=True, exist_ok=True)
    np.savez(CACHE, **data)
    return Run(**data)
