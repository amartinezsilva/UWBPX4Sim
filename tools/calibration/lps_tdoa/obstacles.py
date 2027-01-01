"""UTIL's flight obstacles, as boxes, and the world files that place them.

The corners are UTIL's own survey, copied from scripts/flight-dataset/
visual_obs_const4.py (https://github.com/utiasDSL/util-uwb-dataset): per
constellation 4 trial, each obstacle's four top corners (mm; the script's
bottom corners are the same points at z = 0). Each obstacle is modelled as
a solid box: the rectangle best fitting its top corners (centre, yaw,
length, width; principal axes of the corners), from the floor to their
mean height. Static tests' obstacles come from their four markers the same
way (box_from_corners).

Materials: UTIL's labels ("Metal box", "Wooden box"): metal and wood.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

# Top corners (mm), per trial: {name: (material, corners)}.
TRIALS_MM = {
    2: {"wood_box": ("wood", [[3186.44, 2235.94, 1176.64], [3393.83, 2623.23, 1184.36],
                              [2697.02, 2992.17, 1183.92], [2498.03, 2602.52, 1181.13]])},
    3: {"metal_box": ("metal", [[2729.07, 2952.82, 1127.28], [2940.75, 3392.38, 1125.00],
                                [3552.64, 2557.96, 1125.12], [3762.65, 3000.68, 1122.71]])},
    4: {"metal_box": ("metal", [[2687.61, 2817.24, 1127.49], [2852.76, 3281.56, 1126.42],
                                [3553.28, 2519.73, 1127.18], [3715.45, 2982.98, 1124.24]]),
        "wood_box_1": ("wood", [[-2104.36, 2847.21, 1178.37], [-2799.80, 2480.11, 1169.99],
                                [-2310.25, 3242.73, 1177.92], [-2999.76, 2870.60, 1169.09]]),
        "wood_box_2": ("wood", [[-2376.38, -3193.74, 1187.90], [-2321.36, -4103.39, 1189.12],
                                [-1952.04, -3853.67, 1188.85], [-2747.32, -3431.53, 1190.66]]),
        "wood_box_3": ("wood", [[2876.80, -3583.70, 1200.27], [3666.34, -3160.65, 1199.14],
                                [3300.09, -2919.38, 1197.27], [3239.95, -3816.29, 1198.92]])},
}


@dataclass
class Box:
    name: str
    material: str
    centre: np.ndarray      # xyz of the box's centre (m)
    yaw: float              # rad, of the length axis
    size: np.ndarray        # length, width, height (m)


def box_from_corners(name: str, material: str, top: np.ndarray, floor_z: float = 0.0) -> Box:
    """The rectangle best fitting four top corners (any order), floor to top."""
    xy = top[:, :2]
    c = xy.mean(axis=0)
    w, v = np.linalg.eigh(np.cov((xy - c).T))
    u = v[:, np.argmax(w)]
    n = np.array([-u[1], u[0]])
    pu, pn = (xy - c) @ u, (xy - c) @ n
    c = c + u * (pu.max() + pu.min()) / 2 + n * (pn.max() + pn.min()) / 2
    height = float(top[:, 2].mean()) - floor_z
    yaw = math.atan2(u[1], u[0])
    yaw = (yaw + math.pi / 2) % math.pi - math.pi / 2     # a box's yaw is defined modulo pi
    return Box(name, material, np.array([c[0], c[1], floor_z + height / 2]), yaw,
               np.array([pu.max() - pu.min(), pn.max() - pn.min(), height]))


def trial_boxes(trial: int) -> list[Box]:
    return [box_from_corners(name, material, np.array(corners) / 1000.0)
            for name, (material, corners) in TRIALS_MM.get(trial, {}).items()]


def _rotation(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def crosses(box: Box, p: np.ndarray, a: np.ndarray) -> np.ndarray:
    """Whether each segment from p (rows xyz) to a (xyz) crosses the box (slab test)."""
    R = _rotation(-box.yaw)
    p0, p1 = (p - box.centre) @ R.T, (a - box.centre) @ R.T
    d, half = p1 - p0, np.asarray(box.size) / 2
    lo, hi = np.zeros(len(p0)), np.ones(len(p0))
    for k in range(3):
        par = np.abs(d[:, k]) < 1e-12
        with np.errstate(divide="ignore", invalid="ignore"):
            t0, t1 = (-half[k] - p0[:, k]) / d[:, k], (half[k] - p0[:, k]) / d[:, k]
        inside = np.abs(p0[:, k]) <= half[k]
        lo = np.maximum(lo, np.where(par, np.where(inside, -np.inf, np.inf), np.minimum(t0, t1)))
        hi = np.minimum(hi, np.where(par, np.where(inside, np.inf, -np.inf), np.maximum(t0, t1)))
    return lo <= hi


def edge_detour_cm(box: Box, p: np.ndarray, a: np.ndarray, samples: int = 40) -> np.ndarray:
    """How much longer than the straight line (cm) the shortest path from each p to a is
    via one point on the box's edges: how deep p is in the box's shadow. Paths under a
    box standing on the floor are excluded. Approximate: a path that must wrap two edges
    (over the top, across the box's width) is counted as the shorter one-edge path."""
    h = np.asarray(box.size) / 2
    corners = np.array([[sx * h[0], sy * h[1], sz * h[2]] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)])
    edges = [(i, j) for i in range(8) for j in range(i + 1, 8) if np.sum(corners[i] != corners[j]) == 1]
    u = np.linspace(0.0, 1.0, samples)[:, None]
    pts = np.concatenate([corners[i] + u * (corners[j] - corners[i]) for i, j in edges])
    pts = pts @ _rotation(box.yaw).T + box.centre
    pts = pts[pts[:, 2] > box.centre[2] - h[2] + 0.02]
    via = np.linalg.norm(p[:, None, :] - pts[None], axis=2) + np.linalg.norm(pts - a, axis=1)[None]
    return 100 * (via.min(axis=1) - np.linalg.norm(p - a, axis=1))


COLOURS = {"metal": "0.55 0.57 0.6 1", "wood": "0.6 0.42 0.25 1"}


def model_sdf(box: Box, indent: str = "    ") -> str:
    size = " ".join(f"{v:.3f}" for v in box.size)
    colour = COLOURS.get(box.material, "0.7 0.7 0.7 1")
    x, y, z = box.centre
    return (f"{indent}<model name=\"{box.name}\">\n"
            f"{indent}  <static>true</static>\n"
            f"{indent}  <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {box.yaw:.4f}</pose>\n"
            f"{indent}  <uwb:material>{box.material}</uwb:material>\n"
            f"{indent}  <link name=\"link\">\n"
            f"{indent}    <collision name=\"collision\">\n"
            f"{indent}      <geometry><box><size>{size}</size></box></geometry>\n"
            f"{indent}    </collision>\n"
            f"{indent}    <visual name=\"visual\">\n"
            f"{indent}      <geometry><box><size>{size}</size></box></geometry>\n"
            f"{indent}      <material><ambient>{colour}</ambient><diffuse>{colour}</diffuse></material>\n"
            f"{indent}    </visual>\n"
            f"{indent}  </link>\n"
            f"{indent}</model>\n")


def obstacle_world(boxes: list[Box], name: str = "obstacles") -> str:
    """A minimal world holding only the boxes: what the replay harness reads."""
    return ("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
            "<sdf version=\"1.9\" xmlns:uwb=\"https://github.com/amartinezsilva/UWBPX4Sim\">\n"
            f"  <world name=\"{name}\">\n" + "".join(model_sdf(b) for b in boxes) +
            "  </world>\n</sdf>\n")


# The demo world (worlds/util_nlos.sdf) reproduces trial 4; its models are
# named after the ground-level anchor each box stands in front of.
DEMO_TRIAL = 4
DEMO_NAMES = {"metal_box": "metal_box_2", "wood_box_1": "wood_box_7",
              "wood_box_2": "wood_box_0", "wood_box_3": "wood_box_5"}
DEMO_BEGIN = "    <!-- UTIL flight dataset, constellation 4, trial 4"
DEMO_END = "  </world>"


def update_demo_world(path) -> None:
    """Rewrites the demo world's obstacles (from DEMO_BEGIN to the world's end)."""
    from pathlib import Path
    text = Path(path).read_text()
    start, end = text.index(DEMO_BEGIN), text.index(DEMO_END)
    boxes = trial_boxes(DEMO_TRIAL)
    for b in boxes:
        b.name = DEMO_NAMES[b.name]
    block = (DEMO_BEGIN + ": one metal and\n"
             "         three wooden boxes, as UTIL surveyed them (the corners in\n"
             "         scripts/flight-dataset/visual_obs_const4.py), each a solid box\n"
             "         fitted to its top corners, named after the ground-level anchor it\n"
             "         stands in front of. Generated by\n"
             "         tools/calibration/lps_tdoa/obstacles.py --update-world. Used by\n"
             "         config/demo_util_nlos.yaml; see docs/validation.md, lps_tdoa. -->\n\n" +
             "\n".join(model_sdf(b) for b in boxes))
    Path(path).write_text(text[:start] + block + text[end:])


if __name__ == "__main__":
    import sys
    if len(sys.argv) == 3 and sys.argv[1] == "--update-world":
        update_demo_world(sys.argv[2])
        sys.exit(0)
    for trial in TRIALS_MM:
        for b in trial_boxes(trial):
            print(f"trial {trial} {b.name:11s} {b.material:5s} centre {np.round(b.centre, 3)} "
                  f"yaw {math.degrees(b.yaw):7.1f} deg size {np.round(b.size, 3)}")
