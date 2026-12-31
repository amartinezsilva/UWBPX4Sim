"""Reads a recording: a folder with ranges.csv and poses.csv (see README.md)."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

COLUMNS = {"ranges.csv": ("t", "anchor", "tag", "range"), "poses.csv": ("t", "id", "x", "y", "z")}
MAX_GAP_S = 0.5        # positions aren't interpolated across a longer gap


class RecordingError(Exception):
    """The files can't be used as they are; the message says what to change."""


@dataclass
class Recording:
    t: np.ndarray          # s, one entry per range from here on
    anchor: np.ndarray     # ids, as text
    tag: np.ndarray
    range_m: np.ndarray
    tracks: dict           # id -> rows (t, x, y, z); a single row is a fixed device
    notes: list            # what was dropped, for the report

    def position(self, device: str, t):
        """Position (n, 3) at times t: interpolated, or the fixed one. NaN outside the track or in a gap."""
        track, t = self.tracks[device], np.asarray(t, float)
        if len(track) == 1:
            return np.repeat(track[:, 1:], len(t), axis=0)
        out = np.stack([np.interp(t, track[:, 0], track[:, c]) for c in (1, 2, 3)], -1)
        after = np.clip(np.searchsorted(track[:, 0], t), 1, len(track) - 1)
        gap = track[after, 0] - track[after - 1, 0] > MAX_GAP_S
        out[gap | (t < track[0, 0]) | (t > track[-1, 0])] = np.nan
        return out

    def links(self):
        """(anchor, tag, indices of its ranges in time order) for every pair."""
        for a, g in sorted(set(zip(self.anchor.tolist(), self.tag.tolist()))):
            yield a, g, np.flatnonzero((self.anchor == a) & (self.tag == g))

    def line(self, shift_s: float = 0.0):
        """Vector from the tag to the anchor at each range, the poses read shift_s later."""
        out = np.empty((len(self.t), 3))
        for ids, sign in ((self.anchor, 1), (self.tag, -1)):
            for device in np.unique(ids):
                k = ids == device
                p = sign * self.position(device, self.t[k] + shift_s)
                out[k] = p if sign == 1 else out[k] + p
        return out


def _read(path: Path) -> dict:
    if not path.is_file():
        raise RecordingError(f"{path} not found. A recording is a folder with ranges.csv ({', '.join(COLUMNS['ranges.csv'])}) "
                             f"and poses.csv ({', '.join(COLUMNS['poses.csv'])}).")
    with open(path, newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f, skipinitialspace=True)
        missing = [c for c in COLUMNS[path.name] if c not in (reader.fieldnames or [])]
        if missing:
            raise RecordingError(f"{path.name}: missing column {', '.join(missing)} (found: {', '.join(reader.fieldnames or [])}).")
        rows = list(reader)
    out = {}
    for c in COLUMNS[path.name]:
        if c in ("anchor", "tag", "id"):
            out[c] = np.array([(r[c] or "").strip() for r in rows], dtype=str)
            continue
        try:
            out[c] = np.array([float(r[c]) if (r[c] or "").strip() else np.nan for r in rows])
        except ValueError as e:
            raise RecordingError(f"{path.name}: column {c} has a value that isn't a number ({e}).") from None
    return out


def load(folder: Path) -> Recording:
    r, p = _read(folder / "ranges.csv"), _read(folder / "poses.csv")
    tracks = {}
    ok = np.isfinite(np.stack([p[c] for c in ("t", "x", "y", "z")])).all(0)
    for device in np.unique(p["id"][ok]):
        k = ok & (p["id"] == device)
        rows = np.stack([p[c][k] for c in ("t", "x", "y", "z")], -1)
        tracks[str(device)] = rows[np.unique(rows[:, 0], return_index=True)[1]]
    unknown = sorted((set(r["anchor"].tolist()) | set(r["tag"].tolist())) - set(tracks))
    if unknown:
        raise RecordingError(f"poses.csv has no position for: {', '.join(unknown)} (it has: {', '.join(sorted(tracks))}).")

    order = np.argsort(r["t"], kind="stable")
    rec = Recording(r["t"][order], r["anchor"][order], r["tag"][order], r["range"][order], tracks, [])

    def keep(mask, why):
        if not mask.all():
            rec.notes.append(f"{np.sum(~mask)} of {len(mask)} ranges dropped: {why}")
        for c in ("t", "anchor", "tag", "range_m"):
            setattr(rec, c, getattr(rec, c)[mask])

    keep(np.isfinite(rec.t) & np.isfinite(rec.range_m) & (rec.range_m > 0), "empty, zero or negative")
    if not len(rec.t):
        raise RecordingError("ranges.csv has no valid ranges.")
    span = rec.t[0], rec.t[-1]
    keep(np.isfinite(rec.line()).all(1), f"no position within {MAX_GAP_S} s")
    if not len(rec.t):
        moving = [k for k in tracks.values() if len(k) > 1]
        raise RecordingError(f"No range has a position at its time. Ranges span {span[0]:.1f} to {span[1]:.1f} s, positions "
                             f"{min(k[0, 0] for k in moving):.1f} to {max(k[-1, 0] for k in moving):.1f} s: are both on the same clock?")
    scale = np.median(rec.range_m / np.maximum(np.linalg.norm(rec.line(), axis=1), 0.1))
    for unit, factor in (("cm", 100), ("mm", 1000)):
        if 0.6 < scale / factor < 1.6:
            raise RecordingError(f"The ranges are about {factor} times the true distances: they look like {unit}. Both files must be in metres.")
    return rec
