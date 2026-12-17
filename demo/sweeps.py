"""Limit sweeps: slow test moves pushed beyond the head-shell and rod-shell boundary, to be played through
filter v2 so that the filtered output rides along the limit (docs/live_ui.md, "Limit sweeps").

Each sweep is a chain of min-jerk segments between body-frame keyframes (x, y, z, head tilt, head yaw
relative to the body, body yaw). A tilt is a rotation by ``tilt`` degrees that leans the top of the head
toward the body-frame azimuth ``lean`` (0 = forward, 90 = left, 180 = back, 270 = right); a tilt circle
turns ``lean`` through 360 degrees at a constant tilt and is labelled in eight 45-degree slices named after
the direction the head leans in. The unfiltered requests reach into the shell by design: never play them
as they are (the exported files are flagged ``known_hit`` so the S0 player refuses them).

    python -m demo.sweeps            # summary: duration, peak speeds, segments
    python -m demo.sweeps --write    # demo/sweeps/<name>.requested.json (reachy-collision-trajectory/1)
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path

import numpy as np

from reachy_collision.frames import body_to_world, so3_exp
from reachy_collision.moves import Trajectory

RATE_HZ = 50.0
OUT_DIR = Path(__file__).resolve().parent / "sweeps"
SCHEMA = "reachy-collision-trajectory/1"
LEAN_NAMES = {0: "forward", 45: "forward-left", 90: "left", 135: "back-left", 180: "back", 225: "back-right",
              270: "right", 315: "forward-right"}
TILT_DEG = 35.0
CIRCLE_S = 8.0  # one tilt circle (constant rate between min-jerk ramps, labelled in eight slices)
RAMP_S = 1.0


@dataclass(frozen=True)
class Key:
    """Body-frame keyframe: position [mm], tilt [deg] leaning toward ``lean`` [deg], head yaw relative to the
    body [deg], body yaw [deg]."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    tilt: float = 0.0
    lean: float = 0.0
    yaw: float = 0.0
    body: float = 0.0


@dataclass(frozen=True)
class Segment:
    label: str
    t0: float
    t1: float


@dataclass(frozen=True)
class Sweep:
    name: str
    title: str
    move: Trajectory
    segments: tuple

    def segment_at(self, t):
        """Index of the segment playing at trajectory time t (clamped to the first/last)."""
        for i, s in enumerate(self.segments):
            if t < s.t1:
                return i
        return len(self.segments) - 1


def lean_name(deg):
    return LEAN_NAMES[int(round(deg / 45.0)) % 8 * 45]


def pose(k: Key):
    """World head pose and body yaw [rad] of a keyframe."""
    a = math.radians(k.lean)
    axis = np.array([-math.sin(a), math.cos(a), 0.0])  # axis x z = lean direction: the top leans toward it
    R = so3_exp(math.radians(k.tilt) * axis) @ so3_exp(np.array([0.0, 0.0, math.radians(k.yaw)]))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.array([k.x, k.y, k.z]) * 1e-3
    by = math.radians(k.body)
    return body_to_world(T, by), by


def minjerk(u):
    return 10 * u**3 - 15 * u**4 + 6 * u**5


def tilt_vec(k: Key):
    a = math.radians(k.lean)
    return np.array([k.tilt * math.cos(a), k.tilt * math.sin(a)])


def lerp(a: Key, b: Key, s):
    """Straight min-jerk blend; the tilt is blended as a lean vector (through the centre if it must)."""
    v = (1 - s) * tilt_vec(a) + s * tilt_vec(b)
    tilt = float(np.hypot(*v))
    lean = math.degrees(math.atan2(v[1], v[0])) if tilt > 1e-9 else (b.lean if b.tilt else a.lean)
    f = {n: (1 - s) * getattr(a, n) + s * getattr(b, n) for n in ("x", "y", "z", "yaw", "body")}
    return Key(tilt=tilt, lean=lean, **f)


class Builder:
    def __init__(self, name, title, start=Key()):
        self.name, self.title = name, title
        self.keys = [start]  # one per sample, 50 Hz
        self.segments = []

    @property
    def t(self):
        return (len(self.keys) - 1) / RATE_HZ

    def _samples(self, seconds):
        n = max(1, int(round(seconds * RATE_HZ)))
        return n, minjerk(np.arange(1, n + 1) / n)

    def go(self, label, seconds, **change):
        a = self.keys[-1]
        b = replace(a, **change)
        t0 = self.t
        _, s = self._samples(seconds)
        self.keys += [lerp(a, b, float(x)) for x in s]
        self.keys[-1] = b
        self.segments.append(Segment(f"{self.title}: {label}", t0, self.t))
        return self

    def circle(self, label, seconds=CIRCLE_S, turn=360.0):
        """Turn the lean direction by ``turn`` degrees at a constant rate, with min-jerk velocity ramps of
        RAMP_S at both ends; one labelled slice per 45 degrees."""
        a = self.keys[-1]
        n = max(2, int(round(seconds * RATE_HZ)))
        tt = np.arange(n + 1) / RATE_HZ
        ramp = np.minimum(1.0, np.minimum(minjerk(np.clip(tt / RAMP_S, 0, 1)),
                                          minjerk(np.clip((seconds - tt) / RAMP_S, 0, 1))))
        pos = np.concatenate([[0.0], np.cumsum(0.5 * (ramp[1:] + ramp[:-1]))])
        s = pos[1:] / pos[-1]
        t0 = self.t
        self.keys += [replace(a, lean=a.lean + turn * float(x)) for x in s]
        leans = np.array([k.lean for k in self.keys[-len(s):]])
        bounds = a.lean + np.arange(45.0, abs(turn), 45.0) * np.sign(turn)
        times = [t0] + [t0 + (1 + int(np.argmax(np.sign(turn) * (leans - b) >= 0))) / RATE_HZ for b in bounds]
        times.append(self.t)
        for i in range(len(times) - 1):
            mid = a.lean + np.sign(turn) * (45.0 * i + 22.5)
            name = f"{label} lean {lean_name(mid)}".strip()
            self.segments.append(Segment(f"{self.title}: {name}", times[i], times[i + 1]))
        return self

    def build(self, full_title):
        t = np.arange(len(self.keys)) / RATE_HZ
        poses = [pose(k) for k in self.keys]
        head = np.array([p[0] for p in poses])
        by = np.array([p[1] for p in poses])
        move = Trajectory(self.name, "sweep", t, head, by, [[0.0, 0.0]] * len(t))
        return Sweep(self.name, full_title, move, tuple(self.segments))


def tilt_circle():
    b = Builder("sweep_tilt_circle", "tilt circle z=0", Key(lean=-22.5))
    b.go("tilt out (lean forward)", 1.5, tilt=TILT_DEG).circle("", 9.0)
    b.go("back to centre", 1.5, tilt=0.0)
    b.title = "tilt circle z=-15"
    b.go("down to z -15 mm", 1.0, z=-15.0).go("tilt out (lean forward)", 1.5, tilt=TILT_DEG).circle("", 9.0)
    b.go("back to centre and up", 1.5, tilt=0.0, z=0.0)
    return b.build("Tilt circle 35°, z = 0 then −15 mm")


def yaw_tilt():
    b = Builder("sweep_yaw_tilt", "yaw +30 tilt circle", Key(lean=-22.5))
    b.go("head yaw +30°", 1.0, yaw=30.0).go("tilt out (lean forward)", 1.5, tilt=TILT_DEG).circle("", 8.0)
    b.go("back to centre", 1.5, tilt=0.0)
    b.title = "yaw -30 tilt circle"
    b.go("head yaw -30°", 2.0, yaw=-30.0).go("tilt out (lean forward)", 1.5, tilt=TILT_DEG).circle("", 8.0)
    b.go("back to centre, yaw 0", 1.5, tilt=0.0, yaw=0.0)
    return b.build("Head yaw ±30° + tilt circle 35°")


def lateral_y():
    b = Builder("sweep_lateral_y", "lateral y")
    b.go("y +50 mm (left: rod 2/5 side lip)", 3.0, y=50.0).go("y -50 mm (right)", 5.0, y=-50.0)
    b.go("back to centre", 3.0, y=0.0)
    b.title = "lateral y roll 15"
    b.go("roll 15° (lean right)", 1.0, tilt=15.0, lean=270.0).go("y +50 mm (left)", 3.0, y=50.0)
    b.go("y -50 mm (right)", 5.0, y=-50.0).go("back to centre, roll 0", 3.0, y=0.0, tilt=0.0)
    return b.build("Lateral y ±50 mm, then with a 15° roll")


def back_x():
    b = Builder("sweep_back_x", "back x")
    b.go("x -40 mm (rods 3/4 back lip)", 2.5, x=-40.0).go("y +30 mm (back-left)", 2.0, y=30.0)
    b.go("y -30 mm (back-right)", 3.5, y=-30.0).go("y 0", 2.0, y=0.0).go("back to centre", 2.5, x=0.0)
    return b.build("Backward x −40 mm, then side to side")


def low_z():
    b = Builder("sweep_low_z", "low z", Key(lean=-22.5))
    b.go("down to z -40 mm", 3.0, z=-40.0).go("tilt 10° (lean forward)", 1.0, tilt=10.0).circle("", 8.0)
    b.go("tilt 0", 1.0, tilt=0.0).go("back up", 3.0, z=0.0)
    return b.build("Low z −40 mm with a 10° tilt circle")


def body_yaw():
    # At z = 0 a relative head yaw of 60 degrees keeps 1.7 mm (rim60): 10 mm lower takes it into the shell.
    b = Builder("sweep_body_yaw", "body yaw z=-10")
    b.go("down to z -10 mm", 1.0, z=-10.0)
    b.go("body +60° (head yaw -60° relative)", 3.0, body=60.0, yaw=-60.0)
    b.go("body -60° (head yaw +60° relative)", 5.0, body=-60.0, yaw=60.0)
    b.go("back to centre and up", 3.0, body=0.0, yaw=0.0, z=0.0)
    return b.build("Body yaw ±60° at z −10 mm, head at a fixed world yaw")


BUILDERS = {"sweep_tilt_circle": tilt_circle, "sweep_yaw_tilt": yaw_tilt, "sweep_lateral_y": lateral_y,
            "sweep_back_x": back_x, "sweep_low_z": low_z, "sweep_body_yaw": body_yaw}
NAMES = list(BUILDERS)
_CACHE = {}


def build(name) -> Sweep:
    if name not in BUILDERS:
        raise KeyError(f"unknown sweep {name!r}")
    if name not in _CACHE:
        _CACHE[name] = BUILDERS[name]()
    return _CACHE[name]


REGIONS = {0: "front", 45: "front-left", 90: "left", 135: "back-left", 180: "back", 225: "back-right",
           270: "right", 315: "front-right"}


def region(azimuth_deg):
    """Shell region of a body-frame azimuth (0 = front, 90 = left)."""
    if azimuth_deg is None or not math.isfinite(azimuth_deg):
        return "?"
    return REGIONS[int(round(azimuth_deg / 45.0)) % 8 * 45]


def _closest(rows):
    """rows: (head mm, head azimuth, per-rod centre-line mm (6,) or None) per sample -> the segment's minima."""
    out = {"head_mm": None, "head_region": None, "rod_mm": None, "rod": None, "samples": len(rows)}
    for head, az, rods in rows:
        if head is not None and math.isfinite(head) and (out["head_mm"] is None or head < out["head_mm"]):
            out["head_mm"], out["head_region"] = round(float(head), 2), region(az)
        if rods is not None and np.all(np.isfinite(rods)):
            i = int(np.argmin(rods))
            if out["rod_mm"] is None or rods[i] < out["rod_mm"]:
                out["rod_mm"], out["rod"] = round(float(rods[i]), 2), i + 1
    return out


def _head(f, T_body):
    """(rim60 head clearance [mm], azimuth of the head witness [deg]) of a body-frame pose."""
    mm, w, _ = f.head.contact(T_body)
    return float(mm), math.degrees(math.atan2(w[1], w[0])) % 360


def _by_segment(sweep, times, rows):
    groups = [[] for _ in sweep.segments]
    for t, row in zip(times, rows):
        groups[sweep.segment_at(t)].append(row)
    return [_closest(g) for g in groups]


def plan_report(sweep: Sweep, traj, f):
    """Per segment, the closest head (rim60, region) and rod (centre-line distance to the rim band, rod 1-6)
    on the planned targets and on the measured poses predicted by filter v2's tracking models.
    ``traj``: the plan (demo.trajectory.Trajectory, 50 Hz), ``f``: a reachy_collision.filter_v2.FilterV2."""
    from reachy_collision.filter_v2 import predict_move
    from reachy_collision.frames import world_to_body

    bodies = [world_to_body(x.head, x.body_yaw) for x in traj.targets]
    planned = []
    for T in bodies:
        if f.ik6(T) is None:
            planned.append((None, None, None))
            continue
        planned.append((*_head(f, T), f.rod_centres(T)))
    p = predict_move(f, bodies)
    predicted = [(p["head"][k], p["azimuth"][k], p["rod_c"][k]) for k in range(len(bodies))]
    times = list(traj.times)
    return [{"segment": s.label, "t0": s.t0, "t1": s.t1, "planned": a, "predicted": b}
            for s, a, b in zip(sweep.segments, _by_segment(sweep, times, planned),
                                _by_segment(sweep, times, predicted))]


def measured_report(sweep: Sweep, samples, f):
    """Per segment, the closest head and rod on the measured states. ``samples``: (trajectory time [s],
    world head pose 4x4, body yaw [rad], measured joints (7,) or None); the rods use the measured Stewart
    joints when given, else the IK of the measured pose."""
    from reachy_collision.frames import world_to_body

    times, rows = [], []
    for t, H, by, joints in samples:
        if not 0 <= t <= sweep.move.t[-1] + 0.5:
            continue
        T = world_to_body(np.asarray(H, float), float(by))
        q6 = None if joints is None or not np.all(np.isfinite(joints)) else np.asarray(joints[1:], float)
        try:
            rods = f.rod_centres(T, q6) if q6 is not None or f.ik6(T) is not None else None
            rows.append((*_head(f, T), rods))
        except Exception:  # noqa: BLE001 - a malformed sample must not cost the report
            continue
        times.append(t)
    return _by_segment(sweep, times, rows)


def peak_speeds(move):
    """(mm/s, deg/s head rotation, deg/s body yaw) peaks of a sweep's requests (world frame)."""
    from scipy.spatial.transform import Rotation

    dt = np.diff(move.t)
    lin = np.linalg.norm(np.diff(move.head[:, :3, 3], axis=0), axis=1) / dt * 1e3
    R = Rotation.from_matrix(move.head[:, :3, :3])
    rot = np.degrees((R[:-1].inv() * R[1:]).magnitude()) / dt
    yaw = np.degrees(np.abs(np.diff(move.body_yaw))) / dt
    return float(lin.max()), float(rot.max()), float(yaw.max())


def document(sweep: Sweep):
    """reachy-collision-trajectory/1 document of the requested sweep (known_hit: the S0 player refuses it)."""
    def num(x):
        return round(float(x), 6)

    m = sweep.move
    frames = [{"t": round(float(t), 4), "head": [[num(v) for v in row] for row in H], "body_yaw": num(by),
               "antennas": [0.0, 0.0]} for t, H, by in zip(m.t, m.head, m.body_yaw)]
    return {"schema": SCHEMA, "move": sweep.name, "source": "sweep", "kind": "requested", "known_hit": True,
            "filter": None, "rate_hz": int(RATE_HZ), "frames": frames}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--write", action="store_true", help=f"write {OUT_DIR.name}/<name>.requested.json")
    args = ap.parse_args()
    for name in NAMES:
        s = build(name)
        lin, rot, yaw = peak_speeds(s.move)
        print(f"{name}: {s.title}, {s.move.t[-1]:.1f} s, {len(s.segments)} segments, peaks {lin:.0f} mm/s, "
              f"{rot:.0f}°/s, body {yaw:.0f}°/s")
        if args.write:
            OUT_DIR.mkdir(exist_ok=True)
            (OUT_DIR / f"{name}.requested.json").write_text(json.dumps(document(s), separators=(",", ":")) + "\n")


if __name__ == "__main__":
    main()
