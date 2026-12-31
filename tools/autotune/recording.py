"""Reads a recording: a folder with ranges.csv (TWR) or tdoa.csv (TDOA), and poses.csv (see README.md)."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

COLUMNS = {"ranges.csv": ("t", "anchor", "tag", "range"), "tdoa.csv": ("t", "anchor_a", "anchor_b", "tag", "tdoa"),
           "poses.csv": ("t", "id", "x", "y", "z")}
MAX_HZ = 20            # faster links are thinned to about this: more values take longer and add little
MAX_GAP_S = 0.5        # positions aren't interpolated across a longer gap


class RecordingError(Exception):
    """The files can't be used as they are; the message says what to change."""


@dataclass
class Recording:
    t: np.ndarray          # s, one entry per range or TDOA value from here on
    anchor: np.ndarray     # ids, as text; in TDOA, anchor B
    tag: np.ndarray
    range_m: np.ndarray    # in TDOA, the distance to B minus the distance to A
    tracks: dict           # id -> rows (t, x, y, z); a single row is a fixed device
    notes: list            # what was dropped, for the report
    anchor_a: np.ndarray | None = None       # only in TDOA
    rate_hz: float = 0.0   # values per second and link, before thinning

    @property
    def tdoa(self) -> bool:
        return self.anchor_a is not None

    @property
    def pair(self):
        """What each value was measured between, besides the tag: the anchor, or "A-B" in TDOA."""
        return np.char.add(np.char.add(self.anchor_a, "-"), self.anchor) if self.tdoa else self.anchor

    def take(self, keep, tracks=None):
        """The recording with only some of its values, and other tracks if given."""
        return Recording(self.t[keep], self.anchor[keep], self.tag[keep], self.range_m[keep], self.tracks if tracks is None else tracks,
                         [], self.anchor_a[keep] if self.tdoa else None, self.rate_hz)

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
        """(anchor or anchor pair, tag, indices of its values in time order) for every link."""
        pair = self.pair
        for a, g in sorted(set(zip(pair.tolist(), self.tag.tolist()))):
            yield a, g, np.flatnonzero((pair == a) & (self.tag == g))

    def line(self, shift_s: float = 0.0, anchor=None):
        """Vector from the tag to the anchor (B in TDOA, unless given) at each range, the poses read shift_s later."""
        out = np.empty((len(self.t), 3))
        for ids, sign in ((self.anchor if anchor is None else anchor, 1), (self.tag, -1)):
            for device in np.unique(ids):
                k = ids == device
                p = sign * self.position(device, self.t[k] + shift_s)
                out[k] = p if sign == 1 else out[k] + p
        return out

    def _legs(self, of, shift_s=0.0):
        """`of` the line to the anchor; in TDOA, B's minus A's."""
        value = of(self.line(shift_s))
        return value - of(self.line(shift_s, self.anchor_a)) if self.tdoa else value

    def truth(self, shift_s: float = 0.0):
        """What a perfect sensor would have measured (m)."""
        return self._legs(lambda v: np.linalg.norm(v, axis=1), shift_s)

    def loss_db(self):
        """Distance loss; in TDOA, the difference between the two anchors'."""
        return self._legs(lambda v: 20 * np.log10(np.maximum(np.linalg.norm(v, axis=1), 1.0)))

    def direction(self):
        """How much a value drops per metre the tag moves along each axis."""
        return self._legs(lambda v: v / np.linalg.norm(v, axis=1, keepdims=True))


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
        if c in ("anchor", "anchor_a", "anchor_b", "tag", "id"):
            out[c] = np.array([(r[c] or "").strip() for r in rows], dtype=str)
            continue
        try:
            out[c] = np.array([float(r[c]) if (r[c] or "").strip() else np.nan for r in rows])
        except ValueError as e:
            raise RecordingError(f"{path.name}: column {c} has a value that isn't a number ({e}).") from None
    return out


def load(folder: Path) -> Recording:
    tdoa = (folder / "tdoa.csv").is_file()
    if tdoa and (folder / "ranges.csv").is_file():
        raise RecordingError(f"{folder} has both ranges.csv (TWR) and tdoa.csv (TDOA): put each in its own folder.")
    name = "tdoa.csv" if tdoa else "ranges.csv"
    r, p = _read(folder / name), _read(folder / "poses.csv")
    if tdoa:
        r["anchor"], r["range"] = r["anchor_b"], r["tdoa"]
    tracks = {}
    ok = np.isfinite(np.stack([p[c] for c in ("t", "x", "y", "z")])).all(0)
    for device in np.unique(p["id"][ok]):
        k = ok & (p["id"] == device)
        rows = np.stack([p[c][k] for c in ("t", "x", "y", "z")], -1)
        tracks[str(device)] = rows[np.unique(rows[:, 0], return_index=True)[1]]
    unknown = sorted(set().union(*(r[c].tolist() for c in ("anchor", "anchor_a", "tag") if c in r)) - set(tracks))
    if unknown:
        raise RecordingError(f"poses.csv has no position for: {', '.join(unknown)} (it has: {', '.join(sorted(tracks))}).")

    order = np.argsort(r["t"], kind="stable")
    rec = Recording(r["t"][order], r["anchor"][order], r["tag"][order], r["range"][order], tracks, [],
                    r["anchor_a"][order] if tdoa else None)

    def keep(mask, why):
        if not mask.all():
            rec.notes.append(f"{np.sum(~mask)} of {len(mask)} values dropped: {why}")
        for c in ("t", "anchor", "tag", "range_m") + (("anchor_a",) if tdoa else ()):
            setattr(rec, c, getattr(rec, c)[mask])

    if tdoa:
        keep(np.isfinite(rec.t) & np.isfinite(rec.range_m), "empty")
        if np.any(rec.anchor == rec.anchor_a):
            raise RecordingError("tdoa.csv has rows with the same anchor as anchor_a and anchor_b.")
    else:
        keep(np.isfinite(rec.t) & np.isfinite(rec.range_m) & (rec.range_m > 0), "empty, zero or negative")
    if not len(rec.t):
        raise RecordingError(f"{name} has no valid values.")
    span = rec.t[0], rec.t[-1]
    keep(np.isfinite(rec.truth()), f"no position within {MAX_GAP_S} s")
    if not len(rec.t):
        moving = [k for k in tracks.values() if len(k) > 1]
        raise RecordingError(f"No value of {name} has a position at its time. They span {span[0]:.1f} to {span[1]:.1f} s, positions "
                             f"{min(k[0, 0] for k in moving):.1f} to {max(k[-1, 0] for k in moving):.1f} s: are both on the same clock?")
    links = [k for _, _, k in rec.links()]
    rec.rate_hz = len(rec.t) / len(links) / len(np.unique(rec.t // 1))
    every = round(rec.rate_hz / MAX_HZ)
    if every > 1:
        notes, rec = rec.notes, rec.take(np.sort(np.concatenate([k[::every] for k in links])))
        rec.notes = [*notes, f"1 of every {every} values used"]
    truth = rec.truth()
    scale = np.median(np.abs(rec.range_m)) / max(np.median(np.abs(truth)), 0.1)
    for unit, factor in (("cm", 100), ("mm", 1000)):
        if 0.6 < scale / factor < 1.6:
            raise RecordingError(f"The values of {name} are about {factor} times the true ones: they look like {unit}. Both files must be in metres.")
    if tdoa and np.median(np.abs(rec.range_m + truth)) < 0.5 * np.median(np.abs(rec.range_m - truth)):
        raise RecordingError("The TDOA values have the opposite sign: they must be the distance to anchor_b minus the distance to "
                             "anchor_a. Swap the two columns' names.")
    return rec
