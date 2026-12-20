"""Strict S0 trajectory parser and timeline sampler."""

from bisect import bisect_right
from dataclasses import dataclass
import json
from pathlib import Path
import re

import numpy as np

from robot.safety.geometry import S0_MARGIN_MM, Segment, Target, matrix, number, vector

SCHEMA = "reachy-collision-trajectory/1"
KNOWN_HITS = {"dying1", "dance2", "dance3", "side_peekaboo", "fear1", "lonely1"}
UNFILTERED = {"requested", "unfiltered"}
EXCLUDED_FROM_S0 = {"fear1": "its targets keep 7.9 mm and the contact came from overshoot; the 8 mm filter barely moves it away from the shell, so it can replay a known hit"}


def exported_matrix(value):
    # S0 export rounds entries to six decimal places; accept only this small
    # drift, then use the same canonical rotation for validation and playback.
    pose = matrix(value, rotation_atol=3e-6)
    u, _, vh = np.linalg.svd(pose[:3, :3])
    pose[:3, :3] = u @ vh
    return pose


def fields(obj, required, optional=()):
    if not isinstance(obj, dict) or not set(required) <= obj.keys() or obj.keys() - set(required) - set(optional):
        raise ValueError(f"expected fields {', '.join(required)} (optional: {', '.join(optional)})")


def unique_fields(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"duplicate JSON field: {key}")
        obj[key] = value
    return obj


@dataclass(frozen=True)
class Trajectory:
    move: str
    kind: str
    rate: float
    times: tuple
    targets: tuple

    @property
    def duration(self):
        return self.times[-1]

    def at(self, t):
        i = bisect_right(self.times, t) - 1
        if i >= len(self.times) - 1 or t == self.times[i]:
            return self.targets[i]
        a, b = self.targets[i:i + 2]
        u = (t - self.times[i]) / (self.times[i + 1] - self.times[i])
        return Segment(a, b).at(u)


def load(path, *, plan_threshold_mm=S0_MARGIN_MM):
    path = Path(path)
    with path.open(encoding="utf-8") as f:
        obj = json.load(f, object_pairs_hook=unique_fields)
    fields(obj, ("schema", "move", "source", "kind", "known_hit", "filter", "rate_hz", "frames"))
    move, kind = obj["move"], obj["kind"]
    if obj["schema"] != SCHEMA or kind not in ("requested", "filtered"):
        raise ValueError("unsupported trajectory schema or kind")
    if not isinstance(move, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", move):
        raise ValueError("invalid move name")
    if obj["source"] not in ("emotions", "dances", "recorded_run", "sweep") or type(obj["known_hit"]) is not bool:
        raise ValueError("invalid source or known_hit")
    name = path.stem.lower()
    name_parts = [p for p in re.split(r"[^a-z0-9]+", name) if p]
    normalized = "_".join(name_parts)
    if kind == "filtered":
        for excluded, reason in EXCLUDED_FROM_S0.items():
            if move.lower() == excluded or f"_{excluded}_" in f"_{normalized}_":
                raise ValueError(f"{excluded} is excluded from S0: {reason}")
    hit = obj["known_hit"] or move.lower() in KNOWN_HITS or any(
        f"_{m}_" in f"_{normalized}_" for m in KNOWN_HITS)
    if hit and (kind == "requested" or UNFILTERED.intersection(name_parts)):
        raise ValueError("refusing a requested/unfiltered trajectory for a known hit")
    optimized = kind == "filtered" and isinstance(obj["filter"], dict) and "method" in obj["filter"]
    if path.name != f"{move}.{kind}.json" and not (optimized and path.name == f"{move}.optimized.json"):
        raise ValueError("filename must agree with metadata: <move>.<kind>.json (or <move>.optimized.json for "
                         "a filtered file with filter.method)")
    provenance = obj["filter"]
    if kind == "requested":
        if provenance is not None:
            raise ValueError("filter must be null for requested trajectories")
    else:
        fields(provenance, ("margin_mm", "geometry", "geometry_hash", "git"), ("method",))
        if number(provenance["margin_mm"], "margin_mm") < plan_threshold_mm:
            raise ValueError(f"filtered trajectory requires at least {plan_threshold_mm:g} mm margin")
        for key in ("geometry", "geometry_hash", "git") + (("method",) if "method" in provenance else ()):
            if not isinstance(provenance[key], str) or not provenance[key].strip():
                raise ValueError(f"filter.{key} must be a non-empty string")

    rate = number(obj["rate_hz"], "rate_hz")
    if not 0 < rate <= 1000:
        raise ValueError("rate_hz must be in (0, 1000]")
    frames = obj["frames"]
    if not isinstance(frames, list) or not frames:
        raise ValueError("frames must be a non-empty array")
    times, targets = [], []
    seen_modified = False
    for i, frame in enumerate(frames):
        fields(frame, ("t", "head", "body_yaw"), ("antennas", "clearance_mm", "modified"))
        t = number(frame["t"], "t")
        if ((i == 0 and t != 0) or (i > 0 and t <= times[-1])
                or abs(t - i / rate) > 1e-5):
            raise ValueError(f"frame {i}: times must start at zero and follow rate_hz within 10 us")
        if "clearance_mm" in frame:
            mm = number(frame["clearance_mm"], "clearance_mm")
        else:
            mm = None
        if hit and (mm is None or mm < plan_threshold_mm):
            raise ValueError(f"known hit frame {i} requires clearance_mm >= {plan_threshold_mm:g}")
        if "modified" in frame and type(frame["modified"]) is not bool:
            raise ValueError("modified must be boolean")
        seen_modified |= frame.get("modified") is True
        antennas = frame.get("antennas")
        targets.append(Target(exported_matrix(frame["head"]), number(frame["body_yaw"], "body_yaw"),
                              None if antennas is None else vector(antennas, 2, "antennas")))
        times.append(t)
    if hit and not seen_modified:
        raise ValueError("filtered known hit requires at least one frame with modified: true")
    return Trajectory(move, kind, rate, tuple(times), tuple(targets))
