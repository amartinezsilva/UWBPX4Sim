#!/usr/bin/env python3

"""Configure UWB anchor/tag layouts and generate per-robot Gazebo models.

This script updates:
  - models/custom_models/<type>_<id>/model.sdf + model.config, one per robot
  - models/custom_models/uwb_static_anchors/, if the layout has static anchors
  - ROS2/px4_sim_offboard/config/uwb_bridge.yaml

The available vehicle types (x500, r1_rover, ...) are listed in
models/vehicles.yaml. Their templates are normally read straight from the PX4
checkout's Tools/simulation/gz/models, so sensor definitions always match the
PX4/Gazebo version actually installed; only the UWB meshes (models/uwb_meshes/)
and the generated UWB links/joints come from this repo.

Layout input supports the multi-robot YAML schema:
uavs:
  - id: 0
    model: x500                      # optional, a uav type from models/vehicles.yaml
    spawn_pose: [x, y, z, roll, pitch, yaw]
    offboard: {... per-vehicle ROS/offboard parameters ...}
    tags:                            # any robot may carry tags, anchors or both
      - {id: 1, position: [x, y, z]}
      - {id: 2, position: [x, y, z], bias_cm: -9.7}   # optional fixed range offset
      - ...
ugvs:
  - id: 0
    model: r1_rover                  # optional, a ugv type from models/vehicles.yaml
    spawn_pose: [x, y, z, roll, pitch, yaw]
    offboard: {... per-vehicle ROS/offboard parameters ...}
    anchors:
      - {id: 1, position: [x, y, z]}
      - ...
static_anchors:                      # optional, fixed in the world instead of on a UGV
  - {id: 5, position: [x, y, z]}     # world coordinates, same frame as spawn_pose
  - ...

`uavs` and `ugvs` may each be empty or omitted, as long as the layout still has
at least one tag and one anchor.

Global tag and anchor ids must be unique. Pair topics remain globally unique as
`aItJ`, where `I` is the unique anchor id and `J` is the unique tag id.
"""

from __future__ import annotations

import argparse
import math
import os
import re
import shutil
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterable, List, Mapping, Optional, Sequence, Tuple
import yaml


DEFAULT_UWB_ROOT = Path(__file__).resolve().parents[1]
VEHICLE_CATALOG_RELPATH = Path("models") / "vehicles.yaml"
UWB_MESHES_DIRNAME = "uwb_meshes"
CUSTOM_MODELS_DIRNAME = "custom_models"
PX4_GZ_MODELS_SUBDIR = Path("Tools") / "simulation" / "gz" / "models"
TAG_MESH_FILENAME = "uwb_tag_eliko.stl"
ANCHOR_MESH_FILENAME = "uwb_anchor_eliko.stl"
STATIC_ANCHORS_MODEL_NAME = "uwb_static_anchors"
VEHICLE_ROLES = ("uav", "ugv")


@dataclass(frozen=True)
class SensorPlacement:
    id: int
    position: Tuple[float, float, float]
    # Fixed range offset of this transceiver (cm), written to its link as
    # <uwb:bias_cm>. None leaves the plugin's random per-pair/per-anchor draw.
    bias_cm: Optional[float] = None


# Namespace of the plugin's custom SDF elements (<uwb:material>, <uwb:bias_cm>).
UWB_XMLNS = "https://github.com/amartinezsilva/UWBPX4Sim"


@dataclass(frozen=True)
class SpawnPose:
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float


@dataclass(frozen=True)
class VehicleType:
    """One entry of models/vehicles.yaml."""

    name: str
    role: str
    autostart: int
    # Exactly one of these is set: a model under PX4's gz models dir, or a
    # template directory inside this repo (relative to the repo root).
    px4_model: Optional[str] = None
    template_dir: Optional[Path] = None
    plugins_from: Optional[str] = None

    def model_name(self, vehicle_id: int) -> str:
        return f"{self.name}_{vehicle_id}"

    def resolve_template_dir(self, px4_models_dir: Path, uwb_root: Path) -> Path:
        if self.px4_model is not None:
            return px4_models_dir / self.px4_model
        return uwb_root / self.template_dir


@dataclass(frozen=True)
class VehicleLayout:
    id: int
    model: VehicleType
    spawn_pose: SpawnPose
    tags: List[SensorPlacement]
    anchors: List[SensorPlacement]
    offboard: dict[str, Any]


@dataclass(frozen=True)
class UwbLayout:
    uavs: List[VehicleLayout]
    ugvs: List[VehicleLayout]
    # Name of a Gazebo world to launch with (e.g. "walls_nlos", or a world
    # PX4 already ships like "baylands") -- resolved by setup_simulator.sh
    # against PX4's worlds directory *after* copying every custom world
    # there, so this can name either kind. None/omitted means PX4's
    # default world.
    world: Optional[str] = None
    # Anchors fixed in the world, positioned in world coordinates rather than
    # relative to a robot.
    static_anchors: List[SensorPlacement] = field(default_factory=list)

    @property
    def all_tags(self) -> List[SensorPlacement]:
        return [tag for vehicle in [*self.uavs, *self.ugvs] for tag in vehicle.tags]

    @property
    def all_anchors(self) -> List[SensorPlacement]:
        return [anchor for vehicle in [*self.uavs, *self.ugvs] for anchor in vehicle.anchors] + self.static_anchors


@dataclass(frozen=True)
class SensorVisualSpec:
    mesh_uri: str
    mesh_scale: Tuple[float, float, float]
    mesh_color: str
    collision_size: Tuple[float, float, float]
    bar_radius: float
    bar_color: str


@dataclass(frozen=True)
class BlockBounds:
    start: int
    end: int
    base_indent: str
    indent_step: str


@dataclass(frozen=True)
class SpawnAssignment:
    vehicle_type: str
    vehicle: VehicleLayout
    model_name: str
    autostart: int
    instance_index: int
    target_system: int


def iter_spawn_vehicles(layout: UwbLayout):
    uavs = {vehicle.id: vehicle for vehicle in layout.uavs}
    ugvs = {vehicle.id: vehicle for vehicle in layout.ugvs}

    for vehicle_id in sorted(set(uavs) | set(ugvs)):
        if vehicle_id in uavs:
            yield "uav", uavs[vehicle_id]
        if vehicle_id in ugvs:
            yield "ugv", ugvs[vehicle_id]


def iter_spawn_assignments(layout: UwbLayout) -> Iterable[SpawnAssignment]:
    for instance_index, (vehicle_type, vehicle) in enumerate(iter_spawn_vehicles(layout), start=1):
        yield SpawnAssignment(
            vehicle_type=vehicle_type,
            vehicle=vehicle,
            model_name=vehicle.model.model_name(vehicle.id),
            autostart=vehicle.model.autostart,
            instance_index=instance_index,
            target_system=instance_index + 1,
        )


def format_spawn_line(assignment: SpawnAssignment) -> str:
    vehicle = assignment.vehicle

    pose = vehicle.spawn_pose
    values = (
        assignment.vehicle_type,
        str(vehicle.id),
        assignment.model_name,
        str(assignment.autostart),
        str(assignment.instance_index),
        f"{pose.x:g}",
        f"{pose.y:g}",
        f"{pose.z:g}",
        f"{pose.roll:g}",
        f"{pose.pitch:g}",
        f"{pose.yaw:g}",
    )
    return "\t".join(values)


def _to_int(value: object, field_name: str) -> int:
    if isinstance(value, bool):
        raise ValueError(f"{field_name} must be an integer, not a boolean.")
    try:
        parsed = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field_name} must be an integer.") from exc
    if parsed < 0:
        raise ValueError(f"{field_name} must be non-negative.")
    return parsed


def _to_xyz(raw: object, field_name: str) -> Tuple[float, float, float]:
    if not isinstance(raw, (list, tuple)) or len(raw) != 3:
        raise ValueError(f"{field_name} must be a 3-element array [x,y,z].")
    try:
        x = float(raw[0])
        y = float(raw[1])
        z = float(raw[2])
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field_name} contains non-numeric values.") from exc
    return (x, y, z)


def _to_float(value: object, field_name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f"{field_name} must be numeric, not a boolean.")
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{field_name} must be numeric.") from exc


def _to_mapping(raw: object, field_name: str) -> dict[str, Any]:
    if raw is None:
        return {}
    if not isinstance(raw, Mapping):
        raise ValueError(f"{field_name} must be a mapping/object.")
    return dict(raw)


def _parse_spawn_pose(raw_pose: object, field_name: str) -> SpawnPose:
    if raw_pose is None:
        return SpawnPose(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    if isinstance(raw_pose, (list, tuple)):
        if len(raw_pose) != 6:
            raise ValueError(f"{field_name} must be a 6-element array [x,y,z,roll,pitch,yaw].")
        return SpawnPose(
            x=_to_float(raw_pose[0], f"{field_name}[0]"),
            y=_to_float(raw_pose[1], f"{field_name}[1]"),
            z=_to_float(raw_pose[2], f"{field_name}[2]"),
            roll=_to_float(raw_pose[3], f"{field_name}[3]"),
            pitch=_to_float(raw_pose[4], f"{field_name}[4]"),
            yaw=_to_float(raw_pose[5], f"{field_name}[5]"),
        )
    raise ValueError(
        f"{field_name} must be a 6-element array [x,y,z,roll,pitch,yaw]."
    )


def _parse_sensor_entries(
    raw_sensors: object,
    *,
    field_name: str,
    sensor_label: str,
    global_seen_ids: set[int],
) -> List[SensorPlacement]:
    if raw_sensors is None:
        return []
    if not isinstance(raw_sensors, list):
        raise ValueError(f"{field_name} must be a list.")

    sensors: List[SensorPlacement] = []
    for idx, raw_sensor in enumerate(raw_sensors):
        entry_name = f"{field_name}[{idx}]"
        if not isinstance(raw_sensor, dict):
            raise ValueError(f"{entry_name} must be an object with 'id' and 'position'.")

        if "id" not in raw_sensor or "position" not in raw_sensor:
            raise ValueError(f"{entry_name} must include 'id' and 'position'.")

        sensor_id = _to_int(raw_sensor["id"], f"{entry_name}.id")
        if sensor_id in global_seen_ids:
            raise ValueError(f"Duplicate {sensor_label} id {sensor_id} found in layout.")
        global_seen_ids.add(sensor_id)

        raw_bias = raw_sensor.get("bias_cm")
        if raw_bias is not None:
            bias_cm = _to_float(raw_bias, f"{entry_name}.bias_cm")
            if not math.isfinite(bias_cm):
                raise ValueError(f"{entry_name}.bias_cm must be a finite number.")
        else:
            bias_cm = None
        sensors.append(
            SensorPlacement(
                id=sensor_id,
                position=_to_xyz(raw_sensor["position"], f"{entry_name}.position"),
                bias_cm=bias_cm,
            )
        )

    sensors.sort(key=lambda sensor: sensor.id)
    return sensors


def load_vehicle_catalog(catalog_path: Path) -> dict[str, VehicleType]:
    data = yaml.safe_load(catalog_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or not data:
        raise ValueError(f"{catalog_path} must map vehicle type names to their definitions.")

    catalog: dict[str, VehicleType] = {}
    for name, raw in data.items():
        entry_name = f"{catalog_path.name}: {name}"
        if not isinstance(name, str) or not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", name):
            raise ValueError(f"{entry_name}: type names must be identifiers (letters, digits, '_').")
        if not isinstance(raw, dict):
            raise ValueError(f"{entry_name} must be a mapping.")

        role = raw.get("role")
        if role not in VEHICLE_ROLES:
            raise ValueError(f"{entry_name}.role must be one of {', '.join(VEHICLE_ROLES)}.")
        if ("px4_model" in raw) == ("template_dir" in raw):
            raise ValueError(f"{entry_name} must set exactly one of 'px4_model' or 'template_dir'.")
        if "autostart" not in raw:
            raise ValueError(f"{entry_name} must include 'autostart'.")

        catalog[name] = VehicleType(
            name=name,
            role=role,
            autostart=_to_int(raw["autostart"], f"{entry_name}.autostart"),
            px4_model=raw.get("px4_model"),
            template_dir=Path(raw["template_dir"]) if "template_dir" in raw else None,
            plugins_from=raw.get("plugins_from"),
        )
    return catalog


def _resolve_vehicle_type(
    raw_model: object, *, role: str, catalog: Mapping[str, VehicleType], field_name: str
) -> VehicleType:
    role_types = [vehicle_type for vehicle_type in catalog.values() if vehicle_type.role == role]
    if raw_model is None:
        if not role_types:
            raise ValueError(f"No '{role}' vehicle type is defined in {VEHICLE_CATALOG_RELPATH}.")
        # First one listed for the role is the default, so older layouts
        # without `model:` keep generating x500 / r1_rover.
        return role_types[0]

    vehicle_type = catalog.get(raw_model) if isinstance(raw_model, str) else None
    if vehicle_type is None or vehicle_type.role != role:
        available = ", ".join(t.name for t in role_types) or "none"
        raise ValueError(f"{field_name} must be a '{role}' type from {VEHICLE_CATALOG_RELPATH} ({available}).")
    return vehicle_type


def _parse_vehicle_layouts(
    raw_vehicles: object,
    *,
    field_name: str,
    role: str,
    catalog: Mapping[str, VehicleType],
    seen_tag_ids: set[int],
    seen_anchor_ids: set[int],
) -> List[VehicleLayout]:
    if not isinstance(raw_vehicles, list):
        raise ValueError(f"{field_name} must be a list.")

    seen_vehicle_ids: set[int] = set()
    vehicles: List[VehicleLayout] = []
    for idx, raw_vehicle in enumerate(raw_vehicles):
        entry_name = f"{field_name}[{idx}]"
        if not isinstance(raw_vehicle, dict):
            raise ValueError(
                f"{entry_name} must be an object with 'id', optional 'spawn_pose', required 'offboard', 'tags' and/or 'anchors'."
            )

        if "id" not in raw_vehicle:
            raise ValueError(f"{entry_name} must include 'id'.")
        if "offboard" not in raw_vehicle:
            raise ValueError(f"{entry_name} must include 'offboard'.")

        vehicle_id = _to_int(raw_vehicle["id"], f"{entry_name}.id")
        if vehicle_id in seen_vehicle_ids:
            raise ValueError(f"Duplicate {field_name[:-1]} id {vehicle_id} found in layout.")
        seen_vehicle_ids.add(vehicle_id)

        tags = _parse_sensor_entries(
            raw_vehicle.get("tags", []),
            field_name=f"{entry_name}.tags",
            sensor_label="tag",
            global_seen_ids=seen_tag_ids,
        )
        anchors = _parse_sensor_entries(
            raw_vehicle.get("anchors", []),
            field_name=f"{entry_name}.anchors",
            sensor_label="anchor",
            global_seen_ids=seen_anchor_ids,
        )
        vehicles.append(
            VehicleLayout(
                id=vehicle_id,
                model=_resolve_vehicle_type(
                    raw_vehicle.get("model"), role=role, catalog=catalog, field_name=f"{entry_name}.model"
                ),
                spawn_pose=_parse_spawn_pose(raw_vehicle.get("spawn_pose"), f"{entry_name}.spawn_pose"),
                tags=tags,
                anchors=anchors,
                offboard=_to_mapping(raw_vehicle["offboard"], f"{entry_name}.offboard"),
            )
        )

    vehicles.sort(key=lambda vehicle: vehicle.id)
    return vehicles


def load_layout(layout_path: Path, catalog_path: Optional[Path] = None) -> UwbLayout:
    data = yaml.safe_load(layout_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("Layout file must be a mapping/object.")

    catalog = load_vehicle_catalog(catalog_path or DEFAULT_UWB_ROOT / VEHICLE_CATALOG_RELPATH)
    seen_tag_ids: set[int] = set()
    seen_anchor_ids: set[int] = set()

    uavs = _parse_vehicle_layouts(
        data.get("uavs") or [],
        field_name="uavs",
        role="uav",
        catalog=catalog,
        seen_tag_ids=seen_tag_ids,
        seen_anchor_ids=seen_anchor_ids,
    )
    ugvs = _parse_vehicle_layouts(
        data.get("ugvs") or [],
        field_name="ugvs",
        role="ugv",
        catalog=catalog,
        seen_tag_ids=seen_tag_ids,
        seen_anchor_ids=seen_anchor_ids,
    )
    static_anchors = _parse_sensor_entries(
        data.get("static_anchors") or [],
        field_name="static_anchors",
        sensor_label="anchor",
        global_seen_ids=seen_anchor_ids,
    )

    world = data.get("world")
    if world is not None:
        if not isinstance(world, str):
            raise ValueError("'world' must be a string (a world name).")
        world = world.strip() or None

    layout = UwbLayout(
        uavs=uavs,
        ugvs=ugvs,
        world=world,
        static_anchors=static_anchors,
    )

    if not layout.all_anchors:
        raise ValueError("Layout must include at least one anchor.")
    if not layout.all_tags:
        raise ValueError("Layout must include at least one tag.")

    return layout


def _find_insertion_bounds(text: str) -> BlockBounds:
    """Empty span right before the closing </model>, indented like base_link.

    PX4's own templates carry no UWB block yet, so the generated one is
    inserted as the model's last top-level element instead of replacing one.
    """
    base_link = re.search(
        r'^(?P<indent>[ \t]*)<link name=["\']base_link["\']>\n(?P<inner_indent>[ \t]*)', text, flags=re.M
    )
    model_ends = list(re.finditer(r"^[ \t]*</model>", text, flags=re.M))
    if not base_link or not model_ends:
        raise RuntimeError("Could not find base_link and </model> to insert the UWB block.")

    base_indent = base_link.group("indent")
    inner_indent = base_link.group("inner_indent")
    if inner_indent.startswith(base_indent) and len(inner_indent) > len(base_indent):
        indent_step = inner_indent[len(base_indent) :]
    else:
        indent_step = "\t" if "\t" in base_indent else "  "

    insert_at = model_ends[-1].start()
    return BlockBounds(start=insert_at, end=insert_at, base_indent=base_indent, indent_step=indent_step)


def _find_block_bounds(text: str, prefix: str) -> Optional[BlockBounds]:
    first_link = re.search(rf'^(?P<indent>[ \t]*)<link name="{re.escape(prefix)}_\d+">', text, flags=re.M)
    if not first_link:
        return None

    first_link_start = first_link.start()
    base_indent = first_link.group("indent")

    joint_pattern = re.compile(
        rf'^[ \t]*<joint name="{re.escape(prefix)}_\d+_joint" type="fixed">[\s\S]*?^[ \t]*</joint>\n?',
        flags=re.M,
    )
    joint_matches = list(joint_pattern.finditer(text))
    if not joint_matches:
        raise RuntimeError(f"Could not find any fixed joints for prefix '{prefix}'.")

    end = joint_matches[-1].end()

    link_head_pattern = re.compile(
        rf'^(?P<link_indent>[ \t]*)<link name="{re.escape(prefix)}_\d+">\n(?P<inner_indent>[ \t]+)<pose>',
        flags=re.M,
    )
    head = link_head_pattern.search(text, pos=first_link_start)
    if head and head.group("inner_indent").startswith(head.group("link_indent")):
        indent_step = head.group("inner_indent")[len(head.group("link_indent")) :]
        if not indent_step:
            indent_step = "  "
    else:
        indent_step = "\t" if "\t" in base_indent else "  "

    return BlockBounds(start=first_link_start, end=end, base_indent=base_indent, indent_step=indent_step)


def _fmt_pose(x: float, y: float, z: float) -> str:
    return f"{x:g} {y:g} {z:g} 0 0 0"


def _rotation_matrix_from_axis_angle(
    axis: Tuple[float, float, float], angle: float
) -> Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]:
    ax, ay, az = axis
    c = math.cos(angle)
    s = math.sin(angle)
    one_c = 1.0 - c
    return (
        (c + ax * ax * one_c, ax * ay * one_c - az * s, ax * az * one_c + ay * s),
        (ay * ax * one_c + az * s, c + ay * ay * one_c, ay * az * one_c - ax * s),
        (az * ax * one_c - ay * s, az * ay * one_c + ax * s, c + az * az * one_c),
    )


def _rpy_from_rotation_matrix(
    rot: Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]
) -> Tuple[float, float, float]:
    r00, _r01, _r02 = rot[0]
    r10, _r11, _r12 = rot[1]
    r20, r21, r22 = rot[2]
    pitch = math.asin(max(-1.0, min(1.0, -r20)))
    roll = math.atan2(r21, r22)
    yaw = math.atan2(r10, r00)
    return roll, pitch, yaw


def _rotation_rpy_from_z_to_vector(vec: Tuple[float, float, float]) -> Tuple[float, float, float]:
    vx, vy, vz = vec
    norm = math.sqrt(vx * vx + vy * vy + vz * vz)
    if norm < 1e-9:
        return 0.0, 0.0, 0.0

    ux, uy, uz = vx / norm, vy / norm, vz / norm
    axis_x, axis_y, axis_z = -uy, ux, 0.0
    axis_norm = math.sqrt(axis_x * axis_x + axis_y * axis_y + axis_z * axis_z)

    if axis_norm < 1e-9:
        if uz >= 0.0:
            return 0.0, 0.0, 0.0
        return math.pi, 0.0, 0.0

    axis = (axis_x / axis_norm, axis_y / axis_norm, axis_z / axis_norm)
    angle = math.acos(max(-1.0, min(1.0, uz)))
    rot = _rotation_matrix_from_axis_angle(axis, angle)
    return _rpy_from_rotation_matrix(rot)


def _gen_sensor_link_block(
    *,
    prefix: str,
    sensor: SensorPlacement,
    base_indent: str,
    step: str,
    spec: SensorVisualSpec,
    label: str,
    mount_point: Tuple[float, float, float] = (0.0, 0.0, 0.0),
    frame: str = "base_link",
) -> str:
    """`mount_point` is where the sensor's bar ends, in the same frame as
    `sensor.position`."""
    i1 = base_indent + step
    i2 = i1 + step
    i3 = i2 + step
    i4 = i3 + step

    pose = _fmt_pose(*sensor.position)
    sx, sy, sz = sensor.position
    bar_vec = (mount_point[0] - sx, mount_point[1] - sy, mount_point[2] - sz)
    bar_len = math.sqrt(bar_vec[0] * bar_vec[0] + bar_vec[1] * bar_vec[1] + bar_vec[2] * bar_vec[2])
    bar_block = ""
    if bar_len > 1e-6:
        bar_roll, bar_pitch, bar_yaw = _rotation_rpy_from_z_to_vector(bar_vec)
        bar_block = (
            f"{i1}<visual name=\"{prefix}_{sensor.id}_bar_vis\">\n"
            f"{i2}<pose>{bar_vec[0] / 2.0:g} {bar_vec[1] / 2.0:g} {bar_vec[2] / 2.0:g} "
            f"{bar_roll:g} {bar_pitch:g} {bar_yaw:g}</pose>\n"
            f"{i2}<geometry>\n"
            f"{i3}<cylinder>\n"
            f"{i4}<radius>{spec.bar_radius:g}</radius>\n"
            f"{i4}<length>{bar_len:g}</length>\n"
            f"{i3}</cylinder>\n"
            f"{i2}</geometry>\n"
            f"{i2}<material>\n"
            f"{i3}<ambient>{spec.bar_color}</ambient>\n"
            f"{i3}<diffuse>{spec.bar_color}</diffuse>\n"
            f"{i2}</material>\n"
            f"{i1}</visual>\n"
        )

    return (
        f'{base_indent}<link name="{prefix}_{sensor.id}">\n'
        f"{i1}<pose>{pose}</pose> <!-- {label} position relative to {frame} -->\n"
        + (f"{i1}<uwb:bias_cm>{sensor.bias_cm:g}</uwb:bias_cm> <!-- fixed range offset, cm -->\n"
           if sensor.bias_cm is not None else "")
        + f"{i1}<inertial>\n"
        f"{i2}<mass>0.0001</mass> <!-- Very small mass -->\n"
        f"{i2}<inertia>\n"
        f"{i3}<ixx>1e-6</ixx>\n"
        f"{i3}<iyy>1e-6</iyy>\n"
        f"{i3}<izz>1e-6</izz>\n"
        f"{i3}<ixy>0</ixy>\n"
        f"{i3}<ixz>0</ixz>\n"
        f"{i3}<iyz>0</iyz>\n"
        f"{i2}</inertia>\n"
        f"{i1}</inertial>\n"
        f"{i1}<visual name=\"{prefix}_{sensor.id}_mesh_vis\">\n"
        f"{i2}<pose>0 0 0 0 0 0</pose>\n"
        f"{i2}<geometry>\n"
        f"{i3}<mesh>\n"
        f"{i4}<uri>{spec.mesh_uri}</uri>\n"
        f"{i4}<scale>{spec.mesh_scale[0]:g} {spec.mesh_scale[1]:g} {spec.mesh_scale[2]:g}</scale>\n"
        f"{i3}</mesh>\n"
        f"{i2}</geometry>\n"
        f"{i2}<material>\n"
        f"{i3}<ambient>{spec.mesh_color}</ambient>\n"
        f"{i3}<diffuse>{spec.mesh_color}</diffuse>\n"
        f"{i2}</material>\n"
        f"{i1}</visual>\n"
        f"{bar_block}"
        f"{i1}<collision name=\"{prefix}_{sensor.id}_collision\">\n"
        f"{i2}<pose>0 0 0 0 0 0</pose>\n"
        f"{i2}<geometry>\n"
        f"{i3}<box>\n"
        f"{i4}<size>{spec.collision_size[0]:g} {spec.collision_size[1]:g} {spec.collision_size[2]:g}</size>\n"
        f"{i3}</box>\n"
        f"{i2}</geometry>\n"
        f"{i1}</collision>\n"
        f"{base_indent}</link>\n"
    )


def _gen_sensor_joint_block(prefix: str, sensor_id: int, base_indent: str, step: str) -> str:
    i1 = base_indent + step
    return (
        f'{base_indent}<joint name="{prefix}_{sensor_id}_joint" type="fixed">\n'
        f"{i1}<parent>base_link</parent>\n"
        f"{i1}<child>{prefix}_{sensor_id}</child>\n"
        f"{base_indent}</joint>\n"
    )


def _gen_sensor_block(
    *,
    prefix: str,
    sensors: Sequence[SensorPlacement],
    base_indent: str,
    step: str,
    spec: SensorVisualSpec,
    label: str,
) -> str:
    blocks: List[str] = []
    for sensor in sensors:
        blocks.append(
            _gen_sensor_link_block(
                prefix=prefix,
                sensor=sensor,
                base_indent=base_indent,
                step=step,
                spec=spec,
                label=label,
            )
        )
        blocks.append(_gen_sensor_joint_block(prefix, sensor.id, base_indent, step))
        blocks.append("")

    return "\n".join(blocks).rstrip() + ("\n" if blocks else "")


def _ensure_uwb_namespace(text: str) -> str:
    """Declare the uwb: prefix on the <sdf> root, which SDFormat requires
    for custom elements such as <uwb:bias_cm>. No-op if already declared."""
    match = re.search(r"<sdf\b[^>]*>", text)
    if not match or "xmlns:uwb" in match.group(0):
        return text
    tag = match.group(0)
    return text.replace(tag, tag[:-1].rstrip() + f' xmlns:uwb="{UWB_XMLNS}">', 1)


def update_model_file(
    model_path: Path,
    *,
    prefix: str,
    sensors: Sequence[SensorPlacement],
    spec: SensorVisualSpec,
    label: str,
) -> None:
    text = model_path.read_text(encoding="utf-8")
    bounds = _find_block_bounds(text, prefix)
    inserting = bounds is None
    if inserting:
        bounds = _find_insertion_bounds(text)

    replacement = _gen_sensor_block(
        prefix=prefix,
        sensors=sensors,
        base_indent=bounds.base_indent,
        step=bounds.indent_step,
        spec=spec,
        label=label,
    )
    if inserting and replacement:
        replacement = "\n" + replacement

    updated = text[: bounds.start] + replacement + text[bounds.end :]
    if any(sensor.bias_cm is not None for sensor in sensors):
        updated = _ensure_uwb_namespace(updated)
    model_path.write_text(updated, encoding="utf-8")


def _rewrite_model_sdf_identity(model_sdf_path: Path, source_model_name: str, target_model_name: str) -> None:
    text = model_sdf_path.read_text(encoding="utf-8")
    updated, count = re.subn(
        r'(<model\s+name=["\'])([^"\']+)(["\'])',
        rf"\1{target_model_name}\3",
        text,
        count=1,
    )
    if count != 1:
        raise RuntimeError(f"Could not rewrite model name in {model_sdf_path}")
    updated = updated.replace(f"model://{source_model_name}/", f"model://{target_model_name}/")
    model_sdf_path.write_text(updated, encoding="utf-8")


def _rewrite_model_config_identity(model_config_path: Path, target_model_name: str) -> None:
    text = model_config_path.read_text(encoding="utf-8")
    updated, count = re.subn(
        r"(<model>\s*<name>)([^<]+)(</name>)",
        rf"\1{target_model_name}\3",
        text,
        count=1,
        flags=re.S,
    )
    if count != 1:
        raise RuntimeError(f"Could not rewrite model.config name in {model_config_path}")
    model_config_path.write_text(updated, encoding="utf-8")


def _extract_plugin_blocks(model_sdf_path: Path) -> list[str]:
    text = model_sdf_path.read_text(encoding="utf-8")
    return re.findall(r"(<plugin\b.*?</plugin>)", text, flags=re.S)


def _append_plugin_blocks(model_sdf_path: Path, plugin_blocks: Sequence[str]) -> None:
    if not plugin_blocks:
        return

    text = model_sdf_path.read_text(encoding="utf-8")
    if "<plugin " in text:
        return

    plugin_text = "\n\n" + "\n\n".join(plugin_blocks) + "\n"
    updated, count = re.subn(
        r"\n\s*</model>\s*\n\s*</sdf>\s*$",
        plugin_text + "\n  </model>\n</sdf>\n",
        text,
        count=1,
    )
    if count != 1:
        raise RuntimeError(f"Could not append plugin blocks to {model_sdf_path}")
    model_sdf_path.write_text(updated, encoding="utf-8")


def _copy_and_prepare_model_dir(
    *,
    template_dir: Path,
    target_dir: Path,
    target_model_name: str,
    extra_meshes: Sequence[Path] = (),
) -> Path:
    if target_dir.exists():
        shutil.rmtree(target_dir)
    shutil.copytree(template_dir, target_dir)
    meshes_dir = target_dir / "meshes"
    meshes_dir.mkdir(exist_ok=True)
    for mesh in extra_meshes:
        shutil.copy2(mesh, meshes_dir / mesh.name)

    model_sdf = target_dir / "model.sdf"
    model_config = target_dir / "model.config"
    _rewrite_model_sdf_identity(model_sdf, template_dir.name, target_model_name)
    _rewrite_model_config_identity(model_config, target_model_name)
    return model_sdf


def generate_static_anchors_model(target_dir: Path, anchors: Sequence[SensorPlacement], anchor_mesh: Path) -> None:
    """One static model holding every static anchor. Its links need no joints:
    a static model has no physics, so they simply stay where they are placed.
    It has no base_link, so the plugin applies no vehicle body loss to them."""
    if target_dir.exists():
        shutil.rmtree(target_dir)
    meshes_dir = target_dir / "meshes"
    meshes_dir.mkdir(parents=True)
    shutil.copy2(anchor_mesh, meshes_dir / anchor_mesh.name)

    spec = _anchor_visual_spec(STATIC_ANCHORS_MODEL_NAME)
    links = "\n".join(
        _gen_sensor_link_block(
            prefix="uwb_anchor",
            sensor=anchor,
            base_indent="    ",
            step="  ",
            spec=spec,
            label="Anchor",
            mount_point=(anchor.position[0], anchor.position[1], 0.0),  # vertical pole to the ground
            frame="world",
        )
        for anchor in anchors
    )
    (target_dir / "model.sdf").write_text(
        '<?xml version="1.0"?>\n'
        f'<sdf version="1.9" xmlns:uwb="{UWB_XMLNS}">\n'
        f'  <model name="{STATIC_ANCHORS_MODEL_NAME}">\n'
        "    <static>true</static>\n"
        f"{links}"
        "  </model>\n"
        "</sdf>\n",
        encoding="utf-8",
    )
    (target_dir / "model.config").write_text(
        '<?xml version="1.0"?>\n'
        "<model>\n"
        f"  <name>{STATIC_ANCHORS_MODEL_NAME}</name>\n"
        '  <sdf version="1.9">model.sdf</sdf>\n'
        "</model>\n",
        encoding="utf-8",
    )


def _tag_visual_spec(model_name: str) -> SensorVisualSpec:
    return SensorVisualSpec(
        mesh_uri=f"model://{model_name}/meshes/{TAG_MESH_FILENAME}",
        mesh_scale=(1.0, 1.0, 1.0),
        mesh_color="0.96 0.55 0.13 1",
        collision_size=(0.052, 0.036, 0.030),
        bar_radius=0.0035,
        bar_color="0.24 0.24 0.24 1",
    )


def _anchor_visual_spec(model_name: str) -> SensorVisualSpec:
    return SensorVisualSpec(
        mesh_uri=f"model://{model_name}/meshes/{ANCHOR_MESH_FILENAME}",
        mesh_scale=(1.0, 1.0, 1.0),
        mesh_color="0.92 0.92 0.92 1",
        collision_size=(0.062, 0.046, 0.040),
        bar_radius=0.004,
        bar_color="0.28 0.28 0.30 1",
    )


def generate_bridge_yaml(layout: UwbLayout) -> str:
    lines: List[str] = []
    lines.append("## ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=uwb_bridge.yaml")
    lines.append("")
    lines.append("# UWB distance topic bridges (GZ_TO_ROS only)")

    def append_bridge(topic: str) -> None:
        lines.extend(
            [
                f'- ros_topic_name: "{topic}"',
                f'  gz_topic_name: "{topic}"',
                '  ros_type_name: "std_msgs/msg/Float64"',
                '  gz_type_name: "gz.msgs.Double"',
                "  subscriber_queue: 10",
                "  publisher_queue: 10",
                "  lazy: false",
                "  direction: GZ_TO_ROS",
                "",
            ]
        )

    anchor_ids = sorted(sensor.id for sensor in layout.all_anchors)
    tag_ids = sorted(sensor.id for sensor in layout.all_tags)

    for anchor_id in anchor_ids:
        for tag_id in tag_ids:
            append_bridge(f"/uwb_gz_simulator/distances/a{anchor_id}t{tag_id}")

    lines.append("# UWB ground-truth distance topic bridges (GZ_TO_ROS only)")
    lines.append("")

    for anchor_id in anchor_ids:
        for tag_id in tag_ids:
            append_bridge(f"/uwb_gz_simulator/distances_ground_truth/a{anchor_id}t{tag_id}")

    # TDOA topics are always bridged too: the mode and the pairing come from
    # the plugin preset, which the layout doesn't know, and unused topics
    # simply stay idle. Both pairings, as the plugin forms them: every anchor
    # against the lowest id (reference), and each against the next in id
    # order, the last against the first (consecutive).
    anchor_pairs = [(anchor_ids[0], anchor_id) for anchor_id in anchor_ids[1:]]
    if len(anchor_ids) > 2:
        anchor_pairs += [(anchor_ids[i], anchor_ids[i + 1]) for i in range(1, len(anchor_ids) - 1)]
        anchor_pairs.append((anchor_ids[-1], anchor_ids[0]))
    tdoa_pairs = [f"a{a}a{b}t{tag_id}" for a, b in anchor_pairs for tag_id in tag_ids]

    lines.append("# UWB TDOA topic bridges (GZ_TO_ROS only)")
    lines.append("")

    for pair in tdoa_pairs:
        append_bridge(f"/uwb_gz_simulator/tdoa/{pair}")

    lines.append("# UWB TDOA ground-truth topic bridges (GZ_TO_ROS only)")
    lines.append("")

    for pair in tdoa_pairs:
        append_bridge(f"/uwb_gz_simulator/tdoa_ground_truth/{pair}")

    while lines and lines[-1] == "":
        lines.pop()
    lines.append("")
    return "\n".join(lines)


def _find_offboard_bridge_targets(uwb_root: Path) -> List[Path]:
    candidates = [uwb_root / "ROS2" / "px4_sim_offboard" / "config" / "uwb_bridge.yaml"]
    targets: List[Path] = []
    seen: set[Path] = set()
    for candidate in candidates:
        resolved = candidate.resolve()
        if candidate.parent.exists() and resolved not in seen:
            seen.add(resolved)
            targets.append(candidate)
    return targets


def _default_offboard_params(role: str, vehicle_id: int) -> dict[str, Any]:
    frame_prefix = f"{role}_{vehicle_id}"
    if role == "uav":
        return {
            "trajectory_csv_file": "trajectory_lemniscate_uav.csv",
            "lookahead_distance": 2.0,
            "cruise_speed": 0.5,
            "odom_error_position": 0.0,
            "odom_error_angle": 0.0,
            "odom_noise_position": 0.0,
            "odom_noise_angle": 0.0,
            "odom_gyro_bias": 0.0,
            "ros_odometry_topic": f"/{frame_prefix}/odom",
            "ros_gt_topic": f"/{frame_prefix}/gt",
            "frame_prefix": frame_prefix,
            "marker_array_topic": f"/{frame_prefix}/gt_marker_array",
            "world_frame_id": "map",
            "wait_for_topic": "",
        }

    return {
        "trajectory_csv_file": "trajectory_lemniscate_agv.csv",
        "lookahead_distance": 2.0,
        "cruise_speed": 0.52,
        "odom_error_position": 0.0,
        "odom_error_angle": 0.0,
        "odom_noise_position": 0.0,
        "odom_noise_angle": 0.0,
        "odom_gyro_bias": 0.0,
        "ros_odometry_topic": f"/{frame_prefix}/odom",
        "ros_gt_topic": f"/{frame_prefix}/gt",
        "frame_prefix": frame_prefix,
        "marker_array_topic": f"/{frame_prefix}/gt_marker_array",
        "distances_list_topic": f"/{frame_prefix}/eliko/Distances",
        "world_frame_id": "map",
        "wait_for_topic": "",
    }


# Offboard params declared as `double` ROS parameters (see
# uav_offboard_control.cpp / agv_offboard_control.cpp) -- rclcpp's parameter
# type checking is strict, so a value that round-trips through YAML/JSON as
# a whole number (e.g. a layout hand-edited or built via the setup GUI with
# "2" instead of "2.0") arrives as a Python int and gets rejected at launch
# with InvalidParameterTypeException, killing the offboard node outright
# (which looks like "trajectories aren't working" since the node never gets
# far enough to open the CSV). Coerced below regardless of where the value
# came from, so this is fixed for existing layout files too, not just new
# GUI saves.
_FLOAT_OFFBOARD_KEYS = ("lookahead_distance", "cruise_speed", "odom_error_position", "odom_error_angle",
                        "odom_noise_position", "odom_noise_angle", "odom_gyro_bias")


def resolve_offboard_params(
    overrides: Mapping[str, Any],
    *,
    role: str,
    vehicle_id: int,
) -> dict[str, Any]:
    merged = _default_offboard_params(role, vehicle_id)
    merged.update(overrides)
    for key in _FLOAT_OFFBOARD_KEYS:
        if key in merged:
            merged[key] = float(merged[key])
    return merged


def _px4_topic_base(instance_index: int) -> str:
    return f"/px4_{instance_index}/fmu"

def _flow_vector(values: Sequence[float]) -> list[float]:
    return [float(value) for value in values]


def node_name(role: str, vehicle_id: int) -> str:
    return f"{role}_offboard_control_{vehicle_id}"


def _mounted_sensor_params(vehicle: VehicleLayout) -> dict[str, Any]:
    params = {f"tags.{tag.id}.position": _flow_vector(list(tag.position)) for tag in vehicle.tags}
    params.update({f"anchors.{anchor.id}.position": _flow_vector(list(anchor.position)) for anchor in vehicle.anchors})
    return params


def build_uav_offboard_params(layout: UwbLayout, assignment: SpawnAssignment) -> dict[str, Any]:
    vehicle = assignment.vehicle
    params = resolve_offboard_params(vehicle.offboard, role="uav", vehicle_id=vehicle.id)
    px4_base = _px4_topic_base(assignment.instance_index)
    pose = vehicle.spawn_pose

    ros_params: dict[str, Any] = {
        "offboard_control_mode_topic": f"{px4_base}/in/offboard_control_mode",
        "trajectory_setpoint_topic": f"{px4_base}/in/trajectory_setpoint",
        "vehicle_command_topic": f"{px4_base}/in/vehicle_command",
        "vehicle_odometry_topic": f"{px4_base}/out/vehicle_odometry",
        "vehicle_local_position_topic": f"{px4_base}/out/vehicle_local_position_v1",
        "vehicle_status_topic": f"{px4_base}/out/vehicle_status_v1",
        "trajectory_csv_file": params["trajectory_csv_file"],
        "ros_odometry_topic": params["ros_odometry_topic"],
        "ros_gt_topic": params["ros_gt_topic"],
        "lookahead_distance": params["lookahead_distance"],
        "cruise_speed": params["cruise_speed"],
        "odom_error_position": params["odom_error_position"],
        "odom_error_angle": params["odom_error_angle"],
        "odom_noise_position": params["odom_noise_position"],
        "odom_noise_angle": params["odom_noise_angle"],
        "odom_gyro_bias": params["odom_gyro_bias"],
        "uav_origin": _flow_vector([pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw]),
        "vehicle_target_system": assignment.target_system,
        "frame_prefix": params["frame_prefix"],
        "marker_array_topic": params["marker_array_topic"],
        "world_frame_id": params["world_frame_id"],
        "wait_for_topic": str(params["wait_for_topic"]),
    }

    ros_params.update(_mounted_sensor_params(vehicle))
    return ros_params


def build_ugv_offboard_params(layout: UwbLayout, assignment: SpawnAssignment) -> dict[str, Any]:
    vehicle = assignment.vehicle
    params = resolve_offboard_params(vehicle.offboard, role="ugv", vehicle_id=vehicle.id)
    px4_base = _px4_topic_base(assignment.instance_index)
    pose = vehicle.spawn_pose

    ros_params: dict[str, Any] = {
        "offboard_control_mode_topic": f"{px4_base}/in/offboard_control_mode",
        "trajectory_setpoint_topic": f"{px4_base}/in/trajectory_setpoint",
        "vehicle_command_topic": f"{px4_base}/in/vehicle_command",
        "vehicle_odometry_topic": f"{px4_base}/out/vehicle_odometry",
        "vehicle_local_position_topic": f"{px4_base}/out/vehicle_local_position_v1",
        "trajectory_csv_file": params["trajectory_csv_file"],
        "ros_odometry_topic": params["ros_odometry_topic"],
        "ros_gt_topic": params["ros_gt_topic"],
        "lookahead_distance": params["lookahead_distance"],
        "cruise_speed": params["cruise_speed"],
        "odom_error_position": params["odom_error_position"],
        "odom_error_angle": params["odom_error_angle"],
        "odom_noise_position": params["odom_noise_position"],
        "odom_noise_angle": params["odom_noise_angle"],
        "odom_gyro_bias": params["odom_gyro_bias"],
        "agv_origin": _flow_vector([pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw]),
        "vehicle_target_system": assignment.target_system,
        "frame_prefix": params["frame_prefix"],
        "marker_array_topic": params["marker_array_topic"],
        "distances_list_topic": params["distances_list_topic"],
        "world_frame_id": params["world_frame_id"],
        "wait_for_topic": str(params["wait_for_topic"]),
        "tags": {"ids": [str(sensor.id) for sensor in layout.all_tags]},
    }

    ros_params.update(_mounted_sensor_params(vehicle))
    return ros_params


def offboard_enabled(offboard: Mapping[str, Any]) -> bool:
    """`offboard: {enabled: false}` spawns the vehicle without an offboard node:
    PX4 is never armed, so the vehicle stays exactly where it spawned. (The UGV
    node also leaves a rover disarmed when its trajectory doesn't move.)"""
    return bool(offboard.get("enabled", True))


def build_offboard_launch_entries(layout: UwbLayout) -> List[Tuple[str, str, dict[str, Any]]]:
    entries: List[Tuple[str, str, dict[str, Any]]] = []
    for assignment in iter_spawn_assignments(layout):
        if not offboard_enabled(assignment.vehicle.offboard):
            continue
        if assignment.vehicle_type == "uav":
            entries.append(
                (node_name("uav", assignment.vehicle.id), "uav_offboard_control", build_uav_offboard_params(layout, assignment))
            )
        else:
            entries.append(
                (node_name("agv", assignment.vehicle.id), "agv_offboard_control", build_ugv_offboard_params(layout, assignment))
            )
    return entries


def _format_generated_model_paths(model_dirs: Iterable[Path]) -> str:
    sorted_dirs = sorted(model_dirs)
    return "\n".join(f"  - {path}" for path in sorted_dirs)


def main() -> None:
    parser = argparse.ArgumentParser(description="Configure UWB layouts and generate per-robot Gazebo models.")
    parser.add_argument(
        "--emit-spawn-layout",
        action="store_true",
        help="Print tab-separated spawn information instead of generating models and bridge files.",
    )
    parser.add_argument(
        "--emit-world",
        action="store_true",
        help="Print the layout's 'world' field (empty if unset) instead of generating models and bridge files.",
    )
    parser.add_argument(
        "--emit-static-anchors-model",
        action="store_true",
        help="Print the static anchors model name (empty if the layout has none) instead of generating models and bridge files.",
    )
    parser.add_argument(
        "--layout",
        required=True,
        type=Path,
        help="Path to layout YAML file.",
    )
    parser.add_argument(
        "--uwb-root",
        type=Path,
        default=Path(__file__).resolve().parents[1],
        help="Path to UWBPX4Sim directory (default: script's parent).",
    )
    parser.add_argument(
        "--px4-dir",
        type=Path,
        default=Path(os.environ.get("PX4_DIR", Path.home() / "PX4-Autopilot")),
        help="PX4-Autopilot checkout whose gz models are used as templates (default: $PX4_DIR or ~/PX4-Autopilot).",
    )
    parser.add_argument(
        "--skip-bridge",
        action="store_true",
        help="Do not regenerate the GZ-to-ROS2 bridge YAML files.",
    )
    args = parser.parse_args()

    uwb_root = args.uwb_root.resolve()
    layout = load_layout(args.layout, uwb_root / VEHICLE_CATALOG_RELPATH)

    if args.emit_spawn_layout:
        for assignment in iter_spawn_assignments(layout):
            print(format_spawn_line(assignment))
        return

    if args.emit_world:
        print(layout.world or "")
        return

    if args.emit_static_anchors_model:
        print(STATIC_ANCHORS_MODEL_NAME if layout.static_anchors else "")
        return

    models_dir = uwb_root / "models"
    custom_models_dir = models_dir / CUSTOM_MODELS_DIRNAME
    px4_models_dir = args.px4_dir.resolve() / PX4_GZ_MODELS_SUBDIR
    tag_mesh = models_dir / UWB_MESHES_DIRNAME / TAG_MESH_FILENAME
    anchor_mesh = models_dir / UWB_MESHES_DIRNAME / ANCHOR_MESH_FILENAME
    bridge_yaml = uwb_root / "ROS2" / "px4_sim_offboard" / "config" / "uwb_bridge.yaml"

    # Only the vehicle types this layout actually uses need their templates.
    used_types = {vehicle.model.name: vehicle.model for vehicle in [*layout.uavs, *layout.ugvs]}
    required_paths = [tag_mesh, anchor_mesh]
    for vehicle_type in used_types.values():
        required_paths.append(vehicle_type.resolve_template_dir(px4_models_dir, uwb_root) / "model.sdf")
        if vehicle_type.plugins_from is not None:
            required_paths.append(px4_models_dir / vehicle_type.plugins_from / "model.sdf")
    for path in required_paths:
        if not path.exists():
            raise FileNotFoundError(f"Required template path not found: {path}")
    if not args.skip_bridge and not bridge_yaml.parent.exists():
        raise FileNotFoundError(f"Bridge config directory not found: {bridge_yaml.parent}")

    custom_models_dir.mkdir(parents=True, exist_ok=True)

    generated_model_dirs: List[Path] = []
    for _, vehicle in iter_spawn_vehicles(layout):
        vehicle_type = vehicle.model
        model_name = vehicle_type.model_name(vehicle.id)
        target_dir = custom_models_dir / model_name
        model_sdf = _copy_and_prepare_model_dir(
            template_dir=vehicle_type.resolve_template_dir(px4_models_dir, uwb_root),
            target_dir=target_dir,
            target_model_name=model_name,
            extra_meshes=(tag_mesh, anchor_mesh),
        )
        update_model_file(
            model_sdf,
            prefix="uwb_tag",
            sensors=vehicle.tags,
            spec=_tag_visual_spec(model_name),
            label="Tag",
        )
        update_model_file(
            model_sdf,
            prefix="uwb_anchor",
            sensors=vehicle.anchors,
            spec=_anchor_visual_spec(model_name),
            label="Anchor",
        )
        if vehicle_type.plugins_from is not None:
            _append_plugin_blocks(
                model_sdf, _extract_plugin_blocks(px4_models_dir / vehicle_type.plugins_from / "model.sdf")
            )
        generated_model_dirs.append(target_dir)

    static_anchors_dir = custom_models_dir / STATIC_ANCHORS_MODEL_NAME
    if layout.static_anchors:
        generate_static_anchors_model(static_anchors_dir, layout.static_anchors, anchor_mesh)
        generated_model_dirs.append(static_anchors_dir)
    elif static_anchors_dir.exists():
        shutil.rmtree(static_anchors_dir)  # left over from a previous layout

    bridge_targets: List[Path] = []
    if not args.skip_bridge:
        bridge_text = generate_bridge_yaml(layout)
        bridge_yaml.write_text(bridge_text, encoding="utf-8")
        bridge_targets.append(bridge_yaml)
        seen_bridge_targets = {bridge_yaml.resolve()}

        for offboard_bridge_yaml in _find_offboard_bridge_targets(uwb_root):
            resolved_target = offboard_bridge_yaml.resolve()
            if resolved_target in seen_bridge_targets:
                continue
            offboard_bridge_yaml.write_text(bridge_text, encoding="utf-8")
            bridge_targets.append(offboard_bridge_yaml)
            seen_bridge_targets.add(resolved_target)

    print(
        "Updated UWB layout:\n"
        f"  - {len(layout.ugvs)} UGV model(s)\n"
        f"  - {len(layout.uavs)} UAV model(s)\n"
        f"  - {len(layout.all_anchors)} anchor(s), {len(layout.static_anchors)} of them static\n"
        f"  - {len(layout.all_tags)} tag(s)\n"
        "Generated models:\n"
        f"{_format_generated_model_paths(generated_model_dirs)}"
        + (
            "\nBridge files:\n" + "\n".join(f"  - {path}" for path in bridge_targets)
            if bridge_targets
            else ""
        )
    )


if __name__ == "__main__":
    main()
