"""Reads the ROS 2 bags of Morón et al.'s TIERS dataset (Cases II-IV).

The bags (SQLite .db3) are read directly; the container's ROS 2 decodes the
OptiTrack poses (geometry_msgs/PoseStamped). The ranges are
sensor_msgs/Range from an older ROS 2 than the container's, which has since
gained a `variance` field, so they're decoded by hand from the CDR bytes:
header, radiation type, then field_of_view, min_range, max_range and range.

Range topics are /uwb/tof/n_<i>/n_<j>/distance, and node n_k rides robot k.
Both directions of a pair carry the same ranges (one measurement, published
twice), so a pair is read once, from its lower-numbered node's topic. Ranges
are rounded to 1 cm here (Case I's are not).
"""

from __future__ import annotations

import re
import sqlite3
import struct
from collections import defaultdict
from pathlib import Path

DEFAULT_DIR = Path.home() / "datasets" / "tiers_uwb"


def _range_cdr(blob: bytes) -> float:
    fmt = "<" if blob[1] == 1 else ">"           # encapsulation: CDR little or big endian
    o = 4 + 8                                     # encapsulation header, stamp (sec, nanosec)
    (n,) = struct.unpack_from(fmt + "I", blob, o)
    o += 4 + n + 1                                # frame_id string, radiation_type (uint8)
    o = 4 + ((o - 4 + 3) // 4) * 4                # floats align to 4, relative to the header
    return struct.unpack_from(fmt + "4f", blob, o)[3]


def read(db: Path):
    """({(i, j): [(t s, range m)]} with i < j, {body: [(t s, x, y, z)]}).

    Bodies are the OptiTrack rigid bodies, by name: "turtlebot<k>" (Cases
    III-IV), "platform_0<k>" and "uwb_0<k>" (Case II)."""
    from geometry_msgs.msg import PoseStamped        # needs the container's ROS 2
    from rclpy.serialization import deserialize_message

    con = sqlite3.connect(db)
    topics = {tid: name for tid, name in con.execute("select id, name from topics")}
    ranges, poses = defaultdict(list), defaultdict(list)
    for tid, stamp, blob in con.execute("select topic_id, timestamp, data from messages order by timestamp"):
        name = topics[tid]
        if m := re.fullmatch(r"/uwb/tof/n_(\d+)/n_(\d+)/distance", name):
            i, j = int(m[1]), int(m[2])
            if i < j:
                ranges[(i, j)].append((stamp * 1e-9, _range_cdr(blob)))
        elif m := re.fullmatch(r"(?:/vrpn_client_node)?/(turtlebot\d+|platform_\d+|uwb_\d+)(?:/pose)?", name):
            p = deserialize_message(blob, PoseStamped).pose.position
            poses[m[1]].append((stamp * 1e-9, p.x, p.y, p.z))
    return dict(ranges), dict(poses)
