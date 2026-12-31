"""Step 3: the preset file. Measured values replace the base preset's; the rest is kept and marked as such."""

from __future__ import annotations

import os
import re
from pathlib import Path

import numpy as np
import yaml

import estimate

PRESETS = Path(__file__).resolve().parents[2] / "uwb_gazebo_plugin" / "presets"
MARK = "written by tools/autotune"
SCOPE = re.compile(r"^(\w+):.*#\s*(radio and environment|radio|environment|setup)\s*$", re.M)
SCOPES = {"multipath_stddev_cm": "environment", "multipath_length_m": "environment", "undetected_path_probability": "environment",
          "undetected_path_mean_cm": "environment", "power_bias_cm_per_db": "radio", "power_bias_ref_loss_db": "radio"}


class PresetError(Exception):
    """The base preset or the name can't be used; the message says why."""


def load_base(name: str) -> tuple[dict, dict]:
    """(parameters, scope of each: radio, environment or setup) of a preset, by name or path."""
    path = Path(name) if name.endswith((".yaml", ".yml")) else PRESETS / f"{name}.yaml"
    if not path.is_file():
        raise PresetError(f"No base preset {name}. There are: {', '.join(sorted(p.stem for p in PRESETS.glob('*.yaml')))}.")
    text = path.read_text(encoding="utf-8")
    params = yaml.safe_load(text)
    if not isinstance(params, dict):
        raise PresetError(f"{path} isn't a preset.")
    return params, {**SCOPES, **dict(SCOPE.findall(text))}


def check_mode(params: dict, name: str, rec) -> None:
    mode, recorded = params.get("uwb_mode", "twr"), "tdoa" if rec.tdoa else "twr"
    if mode != recorded:
        raise PresetError(f"The recording is {recorded.upper()} and the base preset {name} is {mode.upper()}: choose a {recorded.upper()} one.")


def check_name(name: str, folder: Path) -> None:
    if not re.fullmatch(r"\w[\w-]*", name):
        raise PresetError(f"The name {name!r} can only have letters, digits, _ and -.")
    if (PRESETS / f"{name}.yaml").exists():
        raise PresetError(f"There is already a preset called {name}: choose another name.")
    if folder.is_dir() and not os.access(folder, os.W_OK):
        raise PresetError(f"No permission to write in {folder}, where the preset goes. On the host: chmod a+w on that folder.")
    out = folder / f"{name}.yaml"
    if out.exists() and MARK not in out.read_text(encoding="utf-8"):
        raise PresetError(f"{out} exists and this tool didn't write it: choose another name.")


def merge(base: dict, base_name: str, found: list, extra: dict, rec) -> tuple[dict, dict]:
    """(parameters, where each comes from)."""
    params = {k: v for k, v in base.items()}
    source = {k: f"from {base_name}" for k in base}

    def put(key, value, why):
        params[key], source[key] = value, why

    for e in found:
        if e.value is None:            # not measurable, or of a term that is off
            continue
        interval = "" if np.isnan(e.low) else f"{e.low:.2f} to {e.high:.2f}"
        why = f"measured, {interval}" + (f" ({e.note})" if e.note and e.key != "bias_max_cm" else "") if e.value else f"{e.note}" + (f" ({interval})" if interval else "")
        if e.key == "bias_max_cm":
            value = round(e.value, 1)
            put("apply_pair_bias", value > 0, "measured" if value else why)
            put("bias_min_cm", -value if value else 0.0, f"measured, {-e.high:.2f} to {-e.low:.2f}" if value else why)
            put("bias_max_cm", value, why)
        else:
            put(e.key, round(e.value, 2), why)
    links = list(rec.links())
    if rec.tdoa:
        common = set.intersection(*({rec.anchor[k[0]], rec.anchor_a[k[0]]} for _, _, k in links))
        put("tdoa_pairing", "reference" if common else "consecutive", "from the recording's anchor pairs")
    else:
        put("power_bias_ref_loss_db", round(extra["ref_db"], 1), "measured, the recording's median loss")
    put("path_loss_exponent", 2.0, "the tuner's assumption")
    put("update_rate_hz", round(float(np.clip(rec.rate_hz, 1, 75)), 1), "measured, ranges per second and pair")
    return params, source


def write(path: Path, params: dict, source: dict, scopes: dict, base_name: str, mean_cm: float | None) -> None:
    lines = [f'# UWBGazeboSystem plugin parameters -- "{path.stem}" preset, {MARK}.', "#",
             f"# Measured values have their 90 % interval; the rest are {base_name}'s, not checked on this",
             f"# system. How it was fitted and tested: {path.stem}_report.md.", *([] if mean_cm is None else ["#",
             f"# The pairs' mean offset, {mean_cm:+.1f} cm, is left out: calibrate it on your hardware. To simulate",
             "# uncalibrated hardware, add it to bias_min_cm and bias_max_cm."]), ""]
    text = {k: f"{k}: {yaml.safe_dump(v).splitlines()[0]}" for k, v in params.items()}
    width = min(max(map(len, text.values())), 40)
    lines += [f"{text[k]:{width}s}  # {scopes.get(k, 'setup')}; {source[k]}" for k in params]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
