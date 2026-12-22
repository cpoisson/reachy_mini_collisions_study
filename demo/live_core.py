"""Live operator console: run state, filtering on Play and the supervised run (no UI code here).

Every run goes through the A7 safety chain in ``safety/`` and the S0 player's checks in
``demo/play_filtered.py``: pre-flight, checked slow entry from the measured pose, telemetry watchdog,
measured-clearance abort, cancel + hold on stop. ``demo/live_ui.py`` is the Gradio front end.
"""

from __future__ import annotations

import asyncio
from dataclasses import asdict, dataclass, field, replace
from datetime import datetime
import importlib
import json
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

from demo.play_filtered import FILTER_SPEED_FACTOR, check_plan, step_speeds, stream
from demo.trajectory import EXCLUDED_FROM_S0, Trajectory, load as load_trajectory
from robot.safety import Daemon, Guard, Monitor, SafetyError
from robot.safety.daemon import TARGET_HZ
from robot.safety.geometry import NEUTRAL, Segment, Target, clearance_mm
from robot.safety.monitor import PathRejected, cancel_and_hold

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_URL = "http://reachy-mini.local:8000"  # pass --url http://<robot-ip>:8000 if mDNS is unreliable
RISKY = ["dying1", "dance2", "dance3", "side_peekaboo", "fear1", "lonely1", "irritated2", "scared1",
         "headbanger_combo", "helpful1", "amazed1", "downcast1", "waiting", "mini-deep-sleep"]
TYPICAL = ["yes1", "no1", "curious1", "cheerful1", "welcoming2", "laughing2", "understanding2", "thoughtful2",
           "simple_nod", "yeah_nod", "side_to_side_sway"]
# Observed contact on this unit (data/played_2026-12-16); moves labelled light/heavy in the live labels join it.
LABELLED_HITS = {"dying1", "dance2", "dance3", "side_peekaboo", "fear1", "lonely1"}
GEOMETRIES = ("pollen-coarse", "rim60")
DEFAULT_MARGIN = {"pollen-coarse": 8.0, "rim60": 3.0}
DEFAULT_ABORT_MM = 5.0
SPEEDS = (0.25, 0.5, 1.0)
LABELS = ("no contact", "light contact", "heavy contact")
# Planned-path tolerance for filtered output: the filter's segment check is a straight line in pose space,
# the player samples the daemon's goto geometry, and the native filter uses parry, not coal.
FILTER_PLAN_TOL_MM = 0.1
# A move that starts inside the margin (retract poses) may be entered if the path never goes deeper than
# its end point by more than this.
START_INSIDE_TOL_MM = 0.5
# Recovery moves (return to neutral, back off) start where the head is, possibly in contact: the measured
# guard then aborts on a drop below the start clearance minus this, not on the absolute threshold.
RECOVERY_MEASURED_TOL_MM = 1.0
BACK_OFF_MM = 4.0
# Simple page: fixed settings, no gate, measured abort off (monitor and log only).
SIMPLE = dict(geometry="pollen-coarse", margin_mm=8.0, speed=1.0, abort_mm=DEFAULT_ABORT_MM, monitor_only=True,
              accept_contact=True)
# "filtered" is filter v2 (docs/filter_v2.md): rim60 + rods, on the predicted measured pose, retract poses
# with the gentle approach. "filtered_v1" is the per-tick pollen-coarse 8 mm filter, kept for comparison.
SIMPLE_MODES = {"original": ("original",), "filtered": ("filtered",), "both": ("original", "filtered"),
                "filtered_v1": ("filtered_v1",), "both_v1": ("original", "filtered_v1"),
                "optimized": ("optimized",), "both_optimized": ("original", "optimized"),
                # --compare: SafeShell's Rust filter, as in an app, on each shell shape
                "rim60": ("rim60",), "pollen-fine": ("pollen-fine",), "both_shapes": ("rim60", "pollen-fine")}
SHAPES = {"rim60": "SafeShell shape (rim60)", "pollen-fine": "Pollen fine meshes"}
TARGET_CLEARANCE = "Target clearance"
PREDICTIVE_CLEARANCE = "Predictive clearance"
WHOLE_MOVE_OPTIMISATION = "Whole-move optimisation"
V2_GEOMETRY = "rim60"
# Offline-optimised moves (experiments/07_trajectory_optimisation/optimize_trajectory.py): demo/s0/<move>.optimized.json, checked against their
# own geometry and margin (at least this one) before play.
OPTIMIZED_DIR = ROOT / "demo/s0"
OPTIMIZED_MIN_MARGIN_MM = 3.0
SIMPLE_ENTRY_MIN_S = 1.0  # entry/return goto floor
# Entry/return peak speeds on the simple page (3x the advanced page's 10 mm/s, 15 deg/s): about 1 s for a
# start within 16 mm / 24 deg. The path is still checked; library moves themselves go far faster.
SIMPLE_ENTRY_PEAK = dict(peak_m_s=0.03, peak_rad_s=math.radians(45))
SIMPLE_PAUSE_S = 1.0  # pause at neutral between the original and the filtered move
SIMPLE_NEUTRAL_MIN_S = 1.5  # end-of-run return to the idle posture
# The idle posture on the simple page also brings the antennas back to rest (NEUTRAL leaves them).
SIMPLE_IDLE = Target(np.eye(4), 0.0, (0.0, 0.0))
SIMPLE_SETTLE_S = 0.5  # after a stop/error hold, before returning to neutral
# Simple-page path rule: a goto may not go below min(start, end clearance) minus this (never blocked by
# being near the shell); a start in contact (< 0 mm) backs off along the normal first.
SIMPLE_PATH_TOL_MM = 1.0
SIMPLE_NET_TIMEOUT_S = 0.3  # control-call timeout floor: a new connection to the robot can take ~100 ms
SIMPLE_FIRST_SAMPLE_S = 1.0  # telemetry connection setup before the first state (no write before it)
# Limit sweeps (demo/sweeps.py): requests pushed beyond the boundary, so filtered only (never the original),
# at 1x or 0.5x.
SWEEP_MODES = ("filtered", "filtered_v1")
SWEEP_SPEEDS = (1.0, 0.5)


@dataclass
class Settings:
    move: str
    filter_on: bool = True
    geometry: str = "pollen-coarse"
    margin_mm: float = 8.0
    abort_mm: float = DEFAULT_ABORT_MM
    monitor_only: bool = False
    speed: float = 0.25
    accept_contact: bool = False
    optimized: bool = False  # play demo/s0/<move>.optimized.json (filter_on must be True)
    v2: bool = False  # filter v2 (reachy_collision.filter_v2) instead of the per-tick filter (filter_on must be True)
    shape: str = ""  # with v2: SafeShell's filter on this shell shape (SHAPES) instead of the study's filter

    @property
    def playback_label(self):
        if self.optimized:
            return WHOLE_MOVE_OPTIMISATION
        if self.shape:
            return SHAPES[self.shape]
        if self.v2:
            return PREDICTIVE_CLEARANCE
        return TARGET_CLEARANCE if self.filter_on else "Original"

    def validate(self):
        if self.optimized and not self.filter_on:
            raise ValueError("an optimized move is a filtered move: filter_on must be True")
        if self.v2 and (not self.filter_on or self.optimized):
            raise ValueError("filter v2 is a filtered move: filter_on must be True and optimized False")
        if self.geometry not in GEOMETRIES:
            raise ValueError(f"unknown geometry {self.geometry!r}")
        if self.speed not in SPEEDS:
            raise ValueError(f"speed must be one of {SPEEDS}")
        if not (0 <= self.margin_mm <= 12 and 0 <= self.abort_mm <= 10):
            raise ValueError("margin must be in 0-12 mm and the abort threshold in 0-10 mm")
        if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", self.move or ""):
            raise ValueError(f"invalid move name {self.move!r}")


@dataclass
class Plan:
    traj: Trajectory
    planned_mm: list
    requested_mm: list
    modified: int
    ticks: int
    backend: str
    filter_s: float
    entry_threshold_mm: float
    plan_threshold_mm: float  # -inf when the filter is off
    segments: list | None = None  # limit sweeps: per-segment planned and predicted closest head and rod


@dataclass
class LiveRun:
    kind: str  # "play" | "neutral"
    settings: Settings
    log_path: Path
    phase: str = "starting"
    tick: int = 0
    total_ticks: int = 0
    stream_start: float | None = None
    planned: tuple = ((), ())  # playback seconds, mm
    requested: tuple = ((), ())
    measured_t: list = field(default_factory=list)
    measured_mm: list = field(default_factory=list)
    loop_t0: float | None = None
    plan_info: dict = field(default_factory=dict)
    done: bool = False
    aborted: bool = False
    reason: str = ""
    recovery: str = ""
    summary: dict = field(default_factory=dict)
    labels: list = field(default_factory=list)
    held_mm: float | None = None  # clearance of the measured pose held after an abort
    back_off_offered: bool = False
    relative_floor_mm: float | None = None  # recovery moves: start clearance minus the tolerance
    sweep: object = None  # demo.sweeps.Sweep of a limit sweep
    segment: int = -1  # limit sweeps: index of the segment playing
    samples: list = field(default_factory=list)  # limit sweeps: (received, measured state) during the run
    segments: list = field(default_factory=list)  # limit sweeps: per-segment report (after the run)


def describe(error):
    """The underlying reason of an error: ExceptionGroups (TaskGroup) are flattened to their leaves."""
    if isinstance(error, BaseExceptionGroup):
        leaves = []
        for e in error.exceptions:
            leaves.extend(describe(e).split(" | "))
        return " | ".join(dict.fromkeys(leaves))
    text = str(error)
    if not text and error.__cause__ is not None:
        return describe(error.__cause__)
    return f"{type(error).__name__}: {text or 'no details (timeout or closed connection)'}"


def default_contact(geometry):
    """f(world pose, body yaw) -> (signed mm, unit normal in the body frame pointing away from the shell)."""
    from reachy_collision import Envelope

    env = Envelope(geometry)

    def contact(pose, body_yaw):
        c = env.clearance(pose, body_yaw)
        return c.signed_mm, np.asarray(c.normal, float)
    return contact


def back_off_target(measured: Target, normal_body, distance_mm):
    """The measured pose translated along the contact normal (body frame), same orientation and body yaw."""
    from reachy_collision.frames import body_to_world, world_to_body

    t = world_to_body(measured.head, measured.body_yaw)
    t[:3, 3] += np.asarray(normal_body, float) * distance_mm * 1e-3
    return Target(proper(body_to_world(t, measured.body_yaw)), measured.body_yaw)


def say(text):
    if shutil.which("say"):
        subprocess.Popen(["say", text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def announcement(s: Settings) -> str:
    name = re.sub(r"\d+$", "", s.move).replace("_", " ").replace("-", " ").strip()
    speed = {0.25: "quarter speed", 0.5: "half speed", 1.0: "full speed"}[s.speed]
    mode = f"filtered, {s.margin_mm:g} millimetres" if s.filter_on else "original, unfiltered"
    if s.optimized:
        mode = "optimized"
    elif s.v2:
        mode = "filtered, version 2"
    guard = "monitor only" if s.monitor_only else f"abort at {s.abort_mm:g}"
    return f"{name}, {mode}, {speed}, {guard}"


def default_clearance(geometry):
    from reachy_collision import Envelope

    return Envelope(geometry).distance_mm


def default_sweep(name):
    """The limit sweep of that name (demo/sweeps.py), or None."""
    from demo import sweeps

    return sweeps.build(name) if name in sweeps.NAMES else None


def default_loader(name):
    from reachy_collision.moves import load_move

    return load_move(name)


def native_glue():
    """``experiments/08_native_cost/glue.py`` if the Rust extension is importable, else None."""
    try:
        sys.path.insert(0, str(ROOT / "experiments/08_native_cost"))
        return importlib.import_module("glue")
    except ImportError:
        return None
    finally:
        sys.path.remove(str(ROOT / "experiments/08_native_cost"))


def proper(head):
    pose = np.array(head, dtype=float)
    u, _, vt = np.linalg.svd(pose[:3, :3])
    pose[:3, :3] = u @ vt
    pose[3] = (0, 0, 0, 1)
    return pose


def antennas(a):
    return None if a is None else tuple(float(x) for x in a)


def as_trajectory(name, kind, t, heads, yaws, ants):
    targets = tuple(Target(proper(h), float(y), antennas(a)) for h, y, a in zip(heads, yaws, ants))
    rate = 1.0 / float(np.median(np.diff(t))) if len(t) > 1 else TARGET_HZ
    return Trajectory(name, kind, rate, tuple(float(x) for x in t), targets)


def speed_caps(traj):
    caps = np.zeros(3)
    for i, (a, b) in enumerate(zip(traj.targets, traj.targets[1:]), 1):
        caps = np.maximum(caps, step_speeds(a, b, traj.times[i] - traj.times[i - 1]))
    return tuple(caps * FILTER_SPEED_FACTOR)


def v1_speed_caps(traj):
    """Filtered-vs-original speed caps for a v1 plan: 1.25x the original's peak speeds, but at least the v1
    filter's own release floor (25 mm/s, 30 deg/s on rotation and body yaw), at which it may correct an axis
    the request does not move (a limit sweep that never translates, or never turns the body)."""
    from reachy_collision.filter import FilterConfig

    cfg = FilterConfig()
    floor = (cfg.release_mm_s * 1e-3, math.radians(cfg.release_deg_s), math.radians(cfg.release_deg_s))
    return tuple(max(c, f * FILTER_SPEED_FACTOR) for c, f in zip(speed_caps(traj), floor))


def run_filter(move, geometry, margin_mm, *, use_native=True):
    """Filter a library move tick by tick. Returns (poses, body yaws, modified flags, backend, seconds)."""
    from reachy_collision.filter import FilterConfig

    glue = native_glue() if use_native else None
    start = time.perf_counter()
    if glue is not None:
        _, out = glue.run_native(move, FilterConfig(margin_mm=margin_mm), geometry)
        result = ([o["pose"] for o in out], [o["body_yaw"] for o in out], [("modified" in o["flags"]) for o in out])
        backend = "native (Rust)"
    else:
        from reachy_collision import Envelope
        from reachy_collision.offline import run

        _, out = run(move, FilterConfig(margin_mm=margin_mm), Envelope(geometry))
        result = ([r.pose for r in out], [r.body_yaw for r in out], [r.modified for r in out])
        backend = "Python"
    return (*result, backend, time.perf_counter() - start)


def v2_speed_caps(traj):
    """Filtered-vs-original speed caps for a v2 plan: 1.25x the original's peak speeds, as for any filtered
    plan, but at least filter v2's release floor (25 mm/s, 30 deg/s: the speed at which the filter may
    correct a move that never translates or never rotates, e.g. side_to_side_sway). Body yaw: unchanged."""
    from reachy_collision.filter_v2 import V2Config

    cfg = V2Config()
    lin, rot, yaw = speed_caps(traj)
    return (max(lin, cfg.release_mm_s * 1e-3 * FILTER_SPEED_FACTOR / cfg.speed_factor),
            max(rot, math.radians(cfg.release_deg_s) * FILTER_SPEED_FACTOR / cfg.speed_factor), yaw)


def run_filter_v2(move, *, use_native=True):
    """Filter v2 on a library move (Python; native head distances when available).
    Returns (poses, body yaws, modified flags, backend, seconds, allowed)."""
    from reachy_collision.filter_v2 import filter_move

    start = time.perf_counter()
    f, ticks = filter_move(move, use_native=use_native)
    return ([t.pose for t in ticks], [t.body_yaw for t in ticks], [t.modified for t in ticks],
            f"filter v2 (Python, head {f.head.backend})", time.perf_counter() - start, move.name in f.cfg.allow_tags)


def run_safeshell(move, shape):
    """The move through SafeShell's live filter, tick by tick, as an app does. Same outputs as run_filter_v2."""
    import reachy_mini_safeshell as safeshell

    t0 = time.perf_counter()
    f = safeshell.SafePoseFilter(shape, rate_hz=1 / float(np.median(np.diff(move.t))))
    poses, yaws, modified = [], [], []
    for head, yaw in zip(move.head, move.body_yaw):
        try:
            pose, out_yaw = f.step(head, float(yaw), move.name)
        except safeshell.NoSafeOutput as e:
            if not poses:
                raise SafetyError(f"SafeShell ({shape}): no safe first pose") from e
            pose, out_yaw = poses[-1], yaws[-1]
        poses.append(pose)
        yaws.append(out_yaw)
        modified.append(not np.allclose(pose, head, atol=1e-4))
    allowed = move.name in safeshell_retract()
    return poses, yaws, modified, f"SafeShell, {shape}", time.perf_counter() - t0, allowed


def safeshell_retract():
    from reachy_mini_safeshell._core.check import KNOWN_SAFE_RETRACT

    return KNOWN_SAFE_RETRACT


def prepare_v2(s: Settings, move, clearance, requested, *, use_native=True, clearance_factory=None) -> Plan:
    """Filter v2 plan, checked offline: rim60 (its own geometry) at its 3 mm target margin on every frame and
    segment (retract poses: never below their own deepest frame), the library speed cap and at most 1.25x
    the original's speeds; then, as for an optimized plan, every streamed segment with the monitor's
    geometry at the plan's own minimum minus 0.1 mm."""
    from reachy_collision.filter_v2 import V2Config

    poses, yaws, modified, backend, seconds, allowed = (
        run_safeshell(move, s.shape) if s.shape else run_filter_v2(move, use_native=use_native))
    traj = as_trajectory(move.name, "filtered", move.t, poses, yaws, move.antennas or [None] * len(move))
    own = (clearance_factory or default_clearance)(V2_GEOMETRY)
    own_mm = [clearance_mm(own, x) for x in traj.targets]
    if allowed:  # G6: Pollen's retract poses go below the margin by design; never deeper than their plan
        own_threshold = min(own_mm) - FILTER_PLAN_TOL_MM
    else:
        own_threshold = min(V2Config().head_target_mm - FILTER_PLAN_TOL_MM, own_mm[0] - START_INSIDE_TOL_MM)
    check_plan(traj, own, s.speed, own_threshold, v2_speed_caps(requested))
    planned = [clearance_mm(clearance, x) for x in traj.targets]
    plan = min(planned) - FILTER_PLAN_TOL_MM
    check_plan(traj, clearance, s.speed, plan)
    req_mm = [clearance_mm(clearance, x) for x in requested.targets]
    return Plan(traj, planned, req_mm, int(sum(modified)), len(traj.targets), backend, seconds,
                planned[0] - START_INSIDE_TOL_MM, plan)


def load_optimized(directory, move):
    """(trajectory, filter metadata, modified frames) of <directory>/<move>.optimized.json, schema-checked."""
    path = Path(directory) / f"{move}.optimized.json"
    if not path.exists():
        raise SafetyError(f"no optimized trajectory for {move} ({path.name})")
    traj = load_trajectory(path, plan_threshold_mm=OPTIMIZED_MIN_MARGIN_MM)
    doc = json.loads(path.read_text(encoding="utf-8"))
    if doc["filter"].get("geometry") not in GEOMETRIES:
        raise SafetyError(f"optimized trajectory checked on an unknown geometry {doc['filter'].get('geometry')!r}")
    return traj, doc["filter"], sum(bool(f.get("modified")) for f in doc["frames"])


def prepare(s: Settings, move, clearance, *, use_native=True, optimized_dir=OPTIMIZED_DIR,
            clearance_factory=None) -> Plan:
    """Filter (if on) and check the whole plan offline. Raises SafetyError when refused."""
    requested = as_trajectory(move.name, "requested", move.t, move.head, move.body_yaw,
                              move.antennas or [None] * len(move))
    if s.optimized:
        traj, meta, n_modified = load_optimized(optimized_dir, s.move)
        # Offline: the file's own geometry and margin on every frame and segment, the library speed cap and
        # at most 1.25x the original's speeds, as for a filtered plan.
        own = (clearance_factory or default_clearance)(meta["geometry"])
        start_own = clearance_mm(own, traj.targets[0])
        own_threshold = min(float(meta["margin_mm"]) - FILTER_PLAN_TOL_MM, start_own - START_INSIDE_TOL_MM)
        check_plan(traj, own, s.speed, own_threshold, speed_caps(requested))
        # Live, every streamed segment is checked with the monitor's geometry: never below what was checked here.
        planned = [clearance_mm(clearance, x) for x in traj.targets]
        plan = min(planned) - FILTER_PLAN_TOL_MM
        check_plan(traj, clearance, s.speed, plan)
        req_mm = [clearance_mm(clearance, x) for x in requested.targets]
        return Plan(traj, planned, req_mm, n_modified, len(traj.targets), "offline optimiser", 0.0,
                    min(s.margin_mm, planned[0] - START_INSIDE_TOL_MM), plan)
    if s.v2:
        return prepare_v2(s, move, clearance, requested, use_native=use_native, clearance_factory=clearance_factory)
    if s.filter_on:
        poses, yaws, modified, backend, seconds = run_filter(move, s.geometry, s.margin_mm, use_native=use_native)
        traj = as_trajectory(move.name, "filtered", move.t, poses, yaws, move.antennas or [None] * len(move))
        n_modified = int(sum(modified))
    else:
        traj, backend, seconds, n_modified = requested, "off", 0.0, 0
    planned = [clearance_mm(clearance, x) for x in traj.targets]
    req_mm = planned if not s.filter_on else [clearance_mm(clearance, x) for x in requested.targets]
    start_mm = planned[0]
    entry = min(s.margin_mm, start_mm - START_INSIDE_TOL_MM)
    if s.filter_on:
        plan = min(s.margin_mm - FILTER_PLAN_TOL_MM, start_mm - START_INSIDE_TOL_MM)
        check_plan(traj, clearance, s.speed, plan, v1_speed_caps(requested))
    else:
        # Original targets: the point is to allow planned clearance below the margin. Speed caps, the
        # body-yaw seam and the segment range checks remain.
        plan = -math.inf
        check_plan(traj, clearance, s.speed, plan)
    return Plan(traj, planned, req_mm, n_modified, len(traj.targets), backend, seconds, entry, plan)


class Controller:
    """Owns one asyncio loop thread; at most one robot operation at a time."""

    def __init__(self, url=DEFAULT_URL, *, log_dir=ROOT / "logs/ui", labels_path=ROOT / "data/labels_live.jsonl",
                 loader=default_loader, clearance_factory=default_clearance, contact_factory=default_contact,
                 announce=say, use_native=True, optimized_dir=OPTIMIZED_DIR, sweep_source=default_sweep):
        self.url = url
        self.log_dir, self.labels_path = Path(log_dir), Path(labels_path)
        self.loader, self.clearance_factory, self.contact_factory = loader, clearance_factory, contact_factory
        self.announce, self.use_native = announce, use_native
        self.optimized_dir = Path(optimized_dir)
        self.refuse_app = False  # --compare: refuse to play while an app drives the robot
        self.sweep_source = sweep_source
        self._v2_model = None
        self._v2_lock = threading.Lock()
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, name="live-ui-loop", daemon=True)
        self.thread.start()
        self.lock = threading.Lock()
        self.busy = False
        self.run: LiveRun | None = None
        self.last_play: LiveRun | None = None
        self.stop_event = None
        self.monitor = None
        self.future = None
        self._pending_stop = False
        self._log_lock = threading.Lock()
        self._log_file = None
        self._clearance = {}
        self._plans = {}  # (move, filter_on, geometry, margin, speed) -> Plan or SafetyError
        self._plans_lock = threading.Lock()
        self.precomputed = (0, 0)  # done, total
        self.simple_result = ""

    # ------------------------------------------------------------------ gate and labels
    def known_hits(self):
        hits = set(LABELLED_HITS)
        if self.labels_path.exists():
            for line in self.labels_path.read_text(encoding="utf-8").splitlines():
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                if row.get("label") in ("light contact", "heavy contact") and not row.get("filter_on", False):
                    hits.add(row.get("move"))
        return hits

    def needs_acceptance(self, s: Settings) -> str | None:
        if not s.filter_on and s.move in self.known_hits():
            return f"{s.move} touched the shell on this unit when played unfiltered"
        if s.filter_on and s.move in EXCLUDED_FROM_S0:
            return f"{s.move} filtered can still touch: {EXCLUDED_FROM_S0[s.move]}"
        return None

    def gate(self, s: Settings) -> str | None:
        """Why Play is disabled for these settings, or None."""
        if self.busy:
            return "another operation is running"
        if not s.move:
            return "pick a move"
        reason = self.needs_acceptance(s)
        if reason and not s.accept_contact:
            return f"tick 'I accept a possible contact': {reason}"
        return None

    def label(self, run: LiveRun, label: str, note: str = ""):
        if label not in LABELS:
            raise ValueError(f"label must be one of {LABELS}")
        if run is None or not run.done or run.kind != "play":
            raise ValueError("no finished run to label")
        row = {"event": "label", "wall_s": time.time(), "time": datetime.now().isoformat(timespec="seconds"),
               "move": run.settings.move, "filter_on": run.settings.filter_on, "label": label, "note": note,
               "settings": asdict(run.settings), "run_log": str(self._rel(run.log_path)),
               "aborted": run.aborted, "reason": run.reason,
               "min_measured_mm": run.summary.get("min_measured_mm"),
               "min_planned_mm": run.summary.get("min_planned_mm")}
        line = json.dumps(row, allow_nan=False) + "\n"
        with self._log_lock:
            with open(run.log_path, "a", encoding="utf-8") as f:
                f.write(line)
            self.labels_path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.labels_path, "a", encoding="utf-8") as f:
                f.write(line)
        run.labels.append(label)
        return row

    @staticmethod
    def _rel(path):
        try:
            return Path(path).resolve().relative_to(ROOT)
        except ValueError:
            return Path(path)

    # ------------------------------------------------------------------ live threshold changes
    def set_abort(self, abort_mm: float, monitor_only: bool):
        """Apply a measured-abort change to the running monitor (if any); logged."""
        threshold = -math.inf if monitor_only else float(abort_mm)
        if not monitor_only and not 0 <= threshold <= 10:
            raise ValueError("abort threshold must be in 0-10 mm")

        def apply():
            if self.run is not None and not self.run.done:
                self.run.settings.abort_mm, self.run.settings.monitor_only = float(abort_mm), bool(monitor_only)
            if self.monitor is not None:
                floor = self.run.relative_floor_mm if self.run is not None else None
                self.monitor.threshold = threshold if floor is None else min(threshold, floor)
                self._log("threshold_change", abort_mm=float(abort_mm), monitor_only=bool(monitor_only))

        return asyncio.run_coroutine_threadsafe(self._call(apply), self.loop).result(2)

    @staticmethod
    async def _call(fn):
        return fn()

    # ------------------------------------------------------------------ operations
    def start(self, s: Settings) -> LiveRun:
        s.validate()
        with self.lock:
            reason = self.gate(s)
            if reason:
                raise SafetyError(f"Play refused: {reason}")
            run = self._new_run("play", s, f"{s.move}_{'on' if s.filter_on else 'off'}")
            self.future = asyncio.run_coroutine_threadsafe(self._guarded(run, self._play), self.loop)
        return run

    def return_to_neutral(self, s: Settings) -> LiveRun:
        with self.lock:
            if self.busy:
                raise SafetyError("another operation is running")
            run = self._new_run("neutral", s, "neutral_return")
            self.future = asyncio.run_coroutine_threadsafe(self._guarded(run, self._neutral), self.loop)
        return run

    def back_off(self, s: Settings, distance_mm: float = BACK_OFF_MM) -> LiveRun:
        """Slow checked move of a few mm along the contact normal, away from the nearest shell piece."""
        if not 0.5 <= distance_mm <= 10:
            raise ValueError("back-off distance must be in 0.5-10 mm")
        with self.lock:
            if self.busy:
                raise SafetyError("another operation is running")
            run = self._new_run("back_off", s, "back_off")
            self.future = asyncio.run_coroutine_threadsafe(
                self._guarded(run, lambda r: self._back_off(r, float(distance_mm))), self.loop)
        return run

    # ------------------------------------------------------------------ plan cache and the simple page
    @staticmethod
    def _plan_key(s: Settings):
        key = (s.move, s.filter_on, s.optimized, s.v2, s.geometry, float(s.margin_mm), float(s.speed))
        return key + (s.shape,) if s.shape else key

    def has_optimized(self, move: str) -> bool:
        return bool(move) and (self.optimized_dir / f"{move}.optimized.json").exists()

    def plan_for(self, s: Settings, clearance=None) -> Plan:
        """Filtered (or original) and checked plan, cached. Raises the refusal again if it was refused."""
        key = self._plan_key(s)
        with self._plans_lock:
            hit = self._plans.get(key)
        if hit is None and s.speed != 1.0:
            # Same filtered output as at 1x (the filter does not depend on the playback speed); only the
            # library speed cap is re-checked at this speed.
            try:
                base = self.plan_for(replace(s, speed=1.0), clearance)
                check_plan(base.traj, clearance or self.clearance_factory(s.geometry), s.speed,
                           base.plan_threshold_mm)
                hit = base
            except SafetyError as e:
                hit = e if str(e).startswith("plan refused") else SafetyError(f"plan refused: {describe(e)}")
            with self._plans_lock:
                self._plans[key] = hit
        if hit is None:
            try:
                sweep = self.sweep(s.move)
                move = sweep.move if sweep is not None else self.loader(s.move)
                hit = prepare(s, move, clearance or self.clearance_factory(s.geometry),
                              use_native=self.use_native, optimized_dir=self.optimized_dir,
                              clearance_factory=self._clearance_for)
                if sweep is not None:
                    try:
                        hit.segments = self._with_v2_model(
                            lambda f: sweeps_module().plan_report(sweep, hit.traj, f))
                    except Exception:  # noqa: BLE001 - the report is for the operator, not a safety check
                        hit.segments = None
            except (SafetyError, ValueError) as e:
                hit = SafetyError(f"plan refused: {describe(e)}")
            with self._plans_lock:
                self._plans[key] = hit
        if isinstance(hit, Exception):
            raise hit
        return hit

    def sweep(self, name):
        """The limit sweep of that name, or None for a library move."""
        return self.sweep_source(name) if name else None

    def _with_v2_model(self, fn):
        """fn(FilterV2) with one shared model (rim60, rods, tracking models), built once, used by one thread."""
        with self._v2_lock:
            if self._v2_model is None:
                from reachy_collision.filter_v2 import FilterV2

                self._v2_model = FilterV2(use_native=self.use_native)
            return fn(self._v2_model)

    def precompute(self, moves, filter_modes=(True, False), sweeps=()):
        """Background: cache the simple page's plans; yields to any running operation."""
        def work():
            clearance = self.clearance_factory(SIMPLE["geometry"])
            jobs = [(m, True, False, True, 1.0) for m in list(moves) + list(sweeps)]  # filter v2 first
            jobs += [(m, f, False, False, 1.0) for m in moves for f in filter_modes]
            jobs += [(m, True, True, False, 1.0) for m in moves if self.has_optimized(m)]
            jobs += [(m, True, False, False, 1.0) for m in sweeps]  # v1, for comparison
            jobs += [(m, True, False, v2, 0.5) for m in sweeps for v2 in (True, False)]
            for i, (move, filter_on, optimized, v2, speed) in enumerate(jobs):
                while self.busy:
                    time.sleep(0.2)
                try:
                    self.plan_for(Settings(move, filter_on, optimized=optimized, v2=v2,
                                           **{**SIMPLE, "speed": speed}), clearance)
                except Exception:
                    pass  # cached refusal, shown when pressed
                self.precomputed = (i + 1, len(jobs))
        thread = threading.Thread(target=work, name="live-ui-precompute", daemon=True)
        thread.start()
        return thread

    def simple_start(self, move: str, mode: str, speed: float = 1.0) -> LiveRun:
        """Original, filtered, optimized, or original then filtered/optimized (checked return to neutral and
        a pause between the two). Limit sweeps: filtered (v2 or v1) only, at 1x or 0.5x."""
        if mode not in SIMPLE_MODES:
            raise ValueError(f"mode must be one of {list(SIMPLE_MODES)}")
        if "optimized" in SIMPLE_MODES[mode] and not self.has_optimized(move):
            raise SafetyError(f"no optimized trajectory for {move}")
        speed = float(speed)
        if self.sweep(move) is not None:
            if mode not in SWEEP_MODES:
                raise SafetyError("a limit sweep is played filtered only (v2, or v1 for comparison): "
                                  "the original reaches into the shell by design")
            if speed not in SWEEP_SPEEDS:
                raise ValueError(f"limit sweep speed must be one of {SWEEP_SPEEDS}")
        elif speed != 1.0:
            raise ValueError("library moves play at 1x on this page (0.5x is for limit sweeps)")
        parts = [Settings(move, kind != "original", optimized=kind == "optimized",
                          v2=kind == "filtered" or kind in SHAPES, shape=kind if kind in SHAPES else "",
                          **{**SIMPLE, "speed": speed})
                 for kind in SIMPLE_MODES[mode]]
        for p in parts:
            p.validate()
        with self.lock:
            if self.busy:
                raise SafetyError("another operation is running")
            self.busy, self._pending_stop, self.simple_result = True, False, ""
            first = LiveRun("play", parts[0], Path(), phase="preparing")
            self.run = first
            self.future = asyncio.run_coroutine_threadsafe(self._simple(parts, first), self.loop)
        return first

    def _open_part(self, s: Settings, run=None):
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        suffix = f"{s.move}_{s.shape if s.shape else 'opt' if s.optimized else 'v2' if s.v2 else 'on' if s.filter_on else 'off'}"
        path, n = self.log_dir / f"{stamp}_{suffix}.jsonl", 2
        while path.exists():
            path, n = self.log_dir / f"{stamp}-{n}_{suffix}.jsonl", n + 1
        run = run or LiveRun("play", s, path)
        run.log_path = path
        run.sweep = self.sweep(s.move)
        self.run = self.last_play = run
        self._log_file = open(path, "x", encoding="utf-8", buffering=1)
        self._log("settings", kind="play", page="simple", url=self.url, git=git_rev(), **asdict(s))
        return run

    def _close_part(self, run):
        run.summary = self._summary(run)
        self._log("summary", **run.summary)
        run.done = True
        run.phase = "aborted" if run.aborted else "completed"
        with self._log_lock:
            self._log_file.close()
            self._log_file = None

    @staticmethod
    def simple_line(run):
        m = run.summary
        during = m.get("min_measured_playback_mm")
        mm = "–" if during is None else f"{during:.1f} mm"
        share = 100 * (m.get("ticks_modified") or 0) / max(1, m.get("filter_frames") or 1)
        label = run.settings.playback_label
        if run.settings.optimized:
            line = f"{label}: min clearance {mm}, {share:.0f} % of ticks modified by the offline optimiser"
        elif run.settings.filter_on:
            line = f"{label}: min clearance {mm}, {share:.0f} % of ticks modified by the filter"
        else:
            line = f"{label}: min clearance {mm}, 0 % of ticks modified (unfiltered)"
        if run.settings.speed != 1.0:
            line = line.replace(":", f" at {run.settings.speed:g}×:", 1)
        if run.aborted:
            line += f" (stopped: {run.reason})"
        return line

    @staticmethod
    def sweep_table(run):
        """Markdown: per segment, the closest head (region) and rod (index), predicted and measured."""
        if not run.segments:
            return ""

        def head(m):
            return "–" if m["head_mm"] is None else f"{m['head_mm']:.1f} mm {m['head_region']}"

        def rod(m):
            return "–" if m["rod_mm"] is None else f"rod {m['rod']} {m['rod_mm']:.1f} mm"

        lines = [f"**{run.sweep.title}**: closest per segment (head: rim60 clearance and shell region; rod: "
                 "centre-line distance to the rim band, the filter rides at about 0.3 mm when slow)",
                 "", "| segment | head predicted | head measured | rod predicted | rod measured |",
                 "|---|---|---|---|---|"]
        for row in run.segments:
            lines.append(f"| {row['segment']} | {head(row['predicted'])} | {head(row['measured'])} | "
                         f"{rod(row['predicted'])} | {rod(row['measured'])} |")
        return "\n".join(lines)

    async def _simple_daemon(self):
        """Persistent HTTP session for the simple page, warmed by the connection-check GET of each run."""
        if getattr(self, "_daemon", None) is None or self._daemon.url_base != self.url:
            if getattr(self, "_daemon", None) is not None:
                await self._daemon.__aexit__(None, None, None)
            self._daemon = Daemon(self.url, execute=True, min_timeout=SIMPLE_NET_TIMEOUT_S)
            self._daemon.url_base = self.url
            await self._daemon.__aenter__()
        return self._daemon

    async def _simple_back_off(self, guard, clearance, contact, kin):
        here = guard.check().measured
        c0 = clearance_mm(clearance, here)
        distance = min(10.0, max(BACK_OFF_MM, 2.0 - c0))  # aim for about +2 mm
        _, normal = contact(here.head, here.body_yaw)
        target = back_off_target(here, normal, distance)
        end = clearance_mm(clearance, target)
        self._log("back_off_plan", start_mm=c0, end_mm=end, distance_mm=distance, normal_body=list(map(float, normal)))
        if end < c0 + distance / 2:
            raise SafetyError(f"back-off along the normal does not clear the shell ({c0:.1f} -> {end:.1f} mm)")
        if not np.all(np.isfinite(kin.ik(target.head, target.body_yaw))):
            raise SafetyError("back-off target is out of reach (no IK solution)")
        guard.plan_threshold = c0 - SIMPLE_PATH_TOL_MM
        await guard.checked_goto(target, min_duration=1.0)
        self._log("backed_off", clearance_mm=clearance_mm(clearance, guard.check().measured))

    async def _simple_reach(self, guard, clearance, contact, kin, target, label, min_duration):
        """Checked goto with the non-decreasing rule; back off first if in contact or if the path is rejected."""
        async def go():
            c0 = clearance_mm(clearance, guard.check().measured)
            guard.plan_threshold = min(c0, clearance_mm(clearance, target)) - SIMPLE_PATH_TOL_MM
            self._log("goto", to=label, start_mm=c0, path_threshold_mm=guard.plan_threshold)
            await guard.checked_goto(target, min_duration=min_duration, **SIMPLE_ENTRY_PEAK)

        async def back_off():
            try:
                await self._simple_back_off(guard, clearance, contact, kin)
                return True
            except (SafetyError, ValueError) as e:  # refused before moving (or path rejected): best effort
                if not isinstance(e, PathRejected) and "back-off" not in str(e):
                    raise
                self._log("back_off_skipped", error=describe(e))
                return False

        if clearance_mm(clearance, guard.check().measured) < 0:
            await back_off()
        try:
            await go()
        except PathRejected as e:
            self._log("goto_rejected", to=label, error=describe(e))
            if not await back_off():
                raise
            await go()

    async def _simple_neutral(self, run, guard, clearance, contact, kin):
        run.phase = "back to neutral"
        await self._simple_reach(guard, clearance, contact, kin, SIMPLE_IDLE, "neutral", SIMPLE_NEUTRAL_MIN_S)
        self._log("at_neutral", clearance_mm=clearance_mm(clearance, guard.check().measured))

    async def _simple_recover(self, run, guard, clearance, contact, kin, error):
        """After a stop or an error: cancel + hold, settle, then the checked return to neutral."""
        run.aborted = True
        run.reason = f"{describe(error)} (during {run.phase})"
        run.phase = "holding"
        try:
            held = await guard._cancel_hold()
            run.recovery = f"hold stored at {clearance_mm(clearance, held.measured):.1f} mm"
        except Exception as e:
            run.recovery = f"hold failed ({describe(e)}); run python -m robot.stop_now --execute --url {self.url}"
            self._log("abort", error=run.reason, recovery=run.recovery)
            return
        self._log("abort", error=run.reason, recovery=run.recovery)
        if guard.monitor.fault is not None:
            run.recovery += f"; no return to neutral without telemetry ({describe(guard.monitor.fault)})"
            return
        await asyncio.sleep(SIMPLE_SETTLE_S)
        self.stop_event.clear()  # STOP again during the return stops it for good
        try:
            await self._simple_neutral(run, guard, clearance, contact, kin)
            run.recovery += "; back at neutral"
        except Exception as e:
            try:
                await guard._cancel_hold()
            except Exception:
                pass
            run.recovery += f"; return to neutral failed ({describe(e)}), hold stored"
        self._log("recovery", recovery=run.recovery)

    async def _simple(self, parts, first):
        self.stop_event = asyncio.Event()
        runs, run = [], None
        try:
            from reachy_collision.kinematics import Kinematics

            clearance = self._clearance_for(SIMPLE["geometry"])
            plans = []
            for s in parts:
                plans.append(await asyncio.to_thread(self.plan_for, s))
            contact = await asyncio.to_thread(self.contact_factory, SIMPLE["geometry"])
            kin = await asyncio.to_thread(Kinematics)
            run = self._open_part(parts[0], first)
            self._log("plan", min_planned_mm=min(plans[0].planned_mm), backend=plans[0].backend,
                      filter_s=plans[0].filter_s, modified=plans[0].modified, frames=plans[0].ticks, cached=True)
            if self.stop_event.is_set() or self._pending_stop:
                raise SafetyError("operator stop before motion")
            self.announce(announcement(parts[0]) if len(parts) == 1 else
                          f"{announcement(parts[0]).split(',')[0]}, original then "
                          f"{'optimized' if parts[1].optimized else 'filtered v2' if parts[1].v2 else 'filtered v1'}")
            daemon = await self._simple_daemon()
            run.phase = "connecting"
            status = await daemon.request("GET", "/api/daemon/status")  # warms the session; the one check
            self._log("connection", **status)
            if status.get("state") != "running":
                raise SafetyError(f"daemon is {status.get('state')}")
            if self.refuse_app:
                app = await daemon.request("GET", "/api/apps/current-app-status")
                if app and app.get("state") in ("starting", "running", "stopping"):
                    raise SafetyError("an app is running on the robot: stop it in the dashboard first")
            monitor = Monitor(daemon, clearance, SIMPLE["abort_mm"], lambda e, **d: self._live_log(self.run)(e, **d),
                              first_sample_s=SIMPLE_FIRST_SAMPLE_S)
            monitor.threshold = -math.inf  # monitor and log only
            async with monitor:
                self.monitor = monitor
                guard = Guard(daemon, monitor, self.stop_event, plan_threshold_mm=SIMPLE["margin_mm"])
                run.phase = "waiting for telemetry"
                await guard.ready()
                await guard.disable_offsets()
                for i, (s, plan) in enumerate(zip(parts, plans)):
                    if i:
                        run = self._open_part(s)
                        self._log("plan", min_planned_mm=min(plan.planned_mm), backend=plan.backend,
                                  filter_s=plan.filter_s, modified=plan.modified, frames=plan.ticks, cached=True)
                    self._set_plan(run, s, plan)
                    try:
                        run.phase = "entry"
                        await self._simple_reach(guard, clearance, contact, kin, plan.traj.targets[0], "first frame",
                                                 SIMPLE_ENTRY_MIN_S)
                        run.phase = "playing"
                        guard.plan_threshold = plan.plan_threshold_mm
                        await stream(guard, plan.traj, s.speed, self._live_log(run))
                        self._log("completed")
                        await self._simple_neutral(run, guard, clearance, contact, kin)
                        if i + 1 < len(parts):
                            run.phase = "pause at neutral"
                            await guard.wait(SIMPLE_PAUSE_S)
                    except Exception as e:
                        await self._simple_recover(run, guard, clearance, contact, kin, e)
                    if run.sweep is not None:
                        await self._sweep_segments(run, plan)
                    runs.append(run)
                    self._close_part(run)
                    if run.aborted:
                        break
        except Exception as e:
            if run is None:  # refused before a log was opened
                run = self._open_part(parts[0], first)
            if not run.done:
                run.aborted = True
                run.reason = f"{describe(e)} (during {run.phase})"
                self._log("error", error=run.reason)
                runs.append(run)
                self._close_part(run)
        finally:
            if run is not None and not run.done:
                self._close_part(run)
            self.simple_result = " · ".join(self.simple_line(r) for r in runs)
            tables = [self.sweep_table(r) for r in runs if r.segments]
            if tables:
                self.simple_result += "\n\n" + "\n\n".join(tables)
            self.monitor, self.stop_event = None, None
            self.busy = False

    async def _sweep_segments(self, run, plan):
        """Per segment of a limit sweep: closest head and rod, planned, predicted (from the cached plan) and
        measured (states received during playback, mapped to trajectory time); logged and kept on the run."""
        try:
            speed, start = run.settings.speed, run.stream_start
            samples = []
            if start is not None:
                for received, st in run.samples:
                    H = np.asarray(st["head_pose"]["m"], float).reshape(4, 4)
                    joints = st.get("head_joints")
                    samples.append(((received - start) * speed, H, float(st["body_yaw"]),
                                    None if joints is None else np.asarray(joints, float)))
            measured = await asyncio.to_thread(
                self._with_v2_model, lambda f: sweeps_module().measured_report(run.sweep, samples, f))
            rows = []
            for i, seg in enumerate(run.sweep.segments):
                known = plan.segments[i] if plan.segments else {"planned": {}, "predicted": {}}
                row = {"segment": seg.label, "t0": seg.t0, "t1": seg.t1, "planned": known["planned"],
                       "predicted": known["predicted"], "measured": measured[i]}
                rows.append(row)
                self._log("sweep_segment", **row)
            run.segments = rows
        except Exception as e:  # noqa: BLE001 - the report never stops the run's own recovery
            self._log("sweep_report_error", error=describe(e))

    def _set_plan(self, run, s, plan):
        t = list(plan.traj.times)
        run.planned = (t, plan.planned_mm)
        run.total_ticks = math.ceil(plan.traj.duration / s.speed * TARGET_HZ) + 1
        run.plan_info = {"backend": plan.backend, "filter_s": plan.filter_s, "modified": plan.modified,
                         "frames": plan.ticks, "entry_threshold_mm": plan.entry_threshold_mm,
                         "plan_threshold_mm": plan.plan_threshold_mm if math.isfinite(plan.plan_threshold_mm) else None}

    def stop(self) -> str:
        """Operator stop: cancel + hold the measured pose. Works with or without a run."""
        with self.lock:
            if self.busy and self.stop_event is not None:
                self.loop.call_soon_threadsafe(self.stop_event.set)
                if self.run is not None:
                    self.run.phase = "stopping"
                return "STOP sent to the running operation (cancel + hold, no retreat)"
            if self.busy:  # still filtering, nothing sent yet
                self._pending_stop = True
                return "STOP: the run is cancelled before any motion"
        try:
            asyncio.run_coroutine_threadsafe(self._hold(), self.loop).result(3)
            return "STOP: moves cancelled, measured hold stored"
        except Exception as e:
            return f"STOP FAILED ({describe(e)}); use python -m robot.stop_now --execute --url {self.url}"

    async def _hold(self):
        async with Daemon(self.url, execute=True, min_timeout=SIMPLE_NET_TIMEOUT_S) as daemon:
            await cancel_and_hold(daemon)

    def wait(self, timeout=None):
        if self.future is not None:
            self.future.result(timeout)

    def close(self):
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(2)

    # ------------------------------------------------------------------ internals
    def _new_run(self, kind, s, suffix):
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        path, n = self.log_dir / f"{stamp}_{suffix}.jsonl", 2
        while path.exists():  # never overwrite a log
            path, n = self.log_dir / f"{stamp}-{n}_{suffix}.jsonl", n + 1
        run = LiveRun(kind, Settings(**asdict(s)), path)
        self.busy, self.run, self._pending_stop = True, run, False
        if kind == "play":
            self.last_play = run
        return run

    def _log(self, event, **details):
        with self._log_lock:
            if self._log_file is not None:
                self._log_file.write(json.dumps({"event": event, "wall_s": time.time(), **details},
                                                allow_nan=False, default=str) + "\n")

    def _clearance_for(self, geometry):
        if geometry not in self._clearance:
            self._clearance[geometry] = self.clearance_factory(geometry)
        return self._clearance[geometry]

    def _live_log(self, run):
        def log(event, **details):
            if event == "state":
                if run.loop_t0 is None:
                    run.loop_t0 = details["received"]
                run.measured_t.append(details["received"])
                run.measured_mm.append(details["clearance_mm"])
                if run.sweep is not None and isinstance(details.get("measured"), dict):
                    run.samples.append((details["received"], details["measured"]))
            elif event == "tick":
                if run.stream_start is None:
                    run.stream_start = details["scheduled"] - details["tick"] / TARGET_HZ
                run.tick = details["tick"]
            self._log(event, **details)
            if event == "tick" and run.sweep is not None:
                i = run.sweep.segment_at(details["trajectory_s"])
                if i != run.segment:
                    run.segment = i
                    self._log("segment", index=i, label=run.sweep.segments[i].label,
                              trajectory_s=details["trajectory_s"])
        return log

    async def _guarded(self, run, body):
        self.stop_event = asyncio.Event()
        try:
            with open(run.log_path, "x", encoding="utf-8", buffering=1) as f:
                self._log_file = f
                self._log("settings", kind=run.kind, url=self.url, git=git_rev(), **asdict(run.settings))
                try:
                    await body(run)
                except Exception as e:
                    run.aborted = True
                    run.reason = run.reason or describe(e)
                    if "measured clearance" in run.reason and run.kind == "play" and run.stream_start is None:
                        run.reason += ("; the head already starts below the abort threshold: "
                                       "use Back off, then Return to neutral")
                    self._log("error", error=run.reason)
                finally:
                    run.summary = self._summary(run)
                    self._log("summary", **run.summary)
                    self._log_file = None
        finally:
            run.phase, run.done = ("aborted" if run.aborted else "completed"), True
            self.monitor, self.stop_event = None, None
            self.busy = False

    def _summary(self, run):
        start = run.stream_start
        during = [mm for t, mm in zip(run.measured_t, run.measured_mm) if start is not None and t >= start]
        plan = run.plan_info
        return {"move": run.settings.move, "kind": run.kind, "filter_on": run.settings.filter_on,
                "completed": not run.aborted, "aborted": run.aborted, "reason": run.reason, "recovery": run.recovery,
                "min_measured_mm": min(run.measured_mm) if run.measured_mm else None,
                "min_measured_playback_mm": min(during) if during else None,
                "min_planned_mm": min(run.planned[1]) if run.planned[1] else None,
                "ticks_sent": run.tick + 1 if start is not None else 0, "ticks_total": run.total_ticks,
                "ticks_modified": plan.get("modified"), "filter_frames": plan.get("frames"),
                "filter_backend": plan.get("backend"), "filter_s": plan.get("filter_s")}

    async def _session(self, run, clearance, entry_threshold, abort_mm, monitor_only):
        """Pre-flight, monitor and guard. Yields (daemon, monitor, guard) or raises before any write."""
        daemon = Daemon(self.url, execute=True)
        await daemon.__aenter__()
        try:
            run.phase = "pre-flight"
            preflight = await daemon.preflight()
            self._log("preflight", **preflight)
            if preflight["problems"]:
                raise SafetyError("pre-flight refused: " + "; ".join(preflight["problems"]))
            if self.stop_event.is_set() or self._pending_stop:
                raise SafetyError("operator stop before motion")
            monitor = Monitor(daemon, clearance, abort_mm, self._live_log(run))
            if monitor_only:
                monitor.threshold = -math.inf
            return daemon, monitor, Guard(daemon, monitor, self.stop_event, plan_threshold_mm=entry_threshold)
        except BaseException:
            await daemon.__aexit__(None, None, None)
            raise

    async def _play(self, run):
        s = run.settings
        run.phase = "filtering" if s.filter_on else "checking"
        clearance = self._clearance_for(s.geometry)
        move = await asyncio.to_thread(self.loader, s.move)
        plan = await asyncio.to_thread(prepare, s, move, self.clearance_factory(s.geometry),
                                       use_native=self.use_native)
        t = [x / s.speed for x in plan.traj.times]
        run.planned = (t, plan.planned_mm)
        run.requested = (t, plan.requested_mm) if s.filter_on else ((), ())
        run.total_ticks = math.ceil(plan.traj.duration / s.speed * TARGET_HZ) + 1
        run.plan_info = {"backend": plan.backend, "filter_s": plan.filter_s, "modified": plan.modified,
                         "frames": plan.ticks, "entry_threshold_mm": plan.entry_threshold_mm,
                         "plan_threshold_mm": plan.plan_threshold_mm if math.isfinite(plan.plan_threshold_mm) else None}
        self._log("plan", min_planned_mm=min(plan.planned_mm), min_requested_mm=min(plan.requested_mm),
                  duration_s=plan.traj.duration / s.speed, **run.plan_info)
        if self.stop_event.is_set() or self._pending_stop:
            raise SafetyError("operator stop before motion")
        self.announce(announcement(s))
        daemon, monitor, guard = await self._session(run, clearance, plan.entry_threshold_mm, s.abort_mm,
                                                     s.monitor_only)
        try:
            async with monitor:
                self.monitor = monitor
                run.phase = "waiting for telemetry"
                await guard.ready()
                current = await daemon.preflight()
                if current["problems"]:
                    raise SafetyError("pre-flight changed: " + "; ".join(current["problems"]))
                try:
                    Segment(guard.check().measured, plan.traj.targets[0]).check(clearance, plan.entry_threshold_mm)
                except ValueError as e:
                    raise SafetyError(f"entry path rejected: {e}") from e
                guard.check()
                try:
                    await guard.disable_offsets()
                    self._log("offsets_disabled")
                    run.phase = "checked slow entry"
                    await guard.checked_goto(plan.traj.targets[0])
                    run.phase = "playing"
                    guard.plan_threshold = plan.plan_threshold_mm
                    await stream(guard, plan.traj, s.speed, self._live_log(run))
                    self._log("completed")
                except Exception as e:
                    await self._abort(run, guard, e, s.margin_mm)
        finally:
            await daemon.__aexit__(None, None, None)

    async def _abort(self, run, guard, error, retreat_mm):
        run.phase = "aborting"
        run.aborted, run.reason = True, describe(error)
        guard.plan_threshold = retreat_mm  # automatic retreat keeps the planned margin
        try:
            run.recovery = await guard.abort()
        except Exception as stop_error:
            run.recovery = (f"automatic stop reported errors ({describe(stop_error)}); "
                            f"run python -m robot.stop_now --execute --url {self.url}")
        self._log("abort", error=run.reason, recovery=run.recovery)
        self._log_hold(run, guard)

    def _log_hold(self, run, guard):
        """Log what the hold sent; offer a back-off when it keeps the head in (or near) contact."""
        held = guard.held
        if held is None:
            return
        mm = clearance_mm(guard.monitor.clearance, held.measured)
        run.held_mm = mm
        self._log("hold", clearance_mm=mm, head=held.measured.head.tolist(), body_yaw=held.measured.body_yaw)
        if mm < 0 or mm < run.settings.abort_mm:
            run.back_off_offered = True
            self._log("back_off_offered", clearance_mm=mm, abort_mm=run.settings.abort_mm,
                      distance_mm=BACK_OFF_MM)

    async def _recovery_start(self, run, guard, monitor, clearance):
        """Wait for telemetry with the abort disabled, then guard relative to the start clearance."""
        s = run.settings
        monitor.threshold = -math.inf  # the start may be below the abort threshold: never block on it
        run.phase = "waiting for telemetry"
        start = await guard.ready()
        start_mm = clearance_mm(clearance, start.measured)
        run.relative_floor_mm = start_mm - RECOVERY_MEASURED_TOL_MM
        if not s.monitor_only:
            monitor.threshold = min(s.abort_mm, run.relative_floor_mm)
        self._log("recovery_guard", start_mm=start_mm, measured_abort_mm=monitor.threshold,
                  path_threshold_mm=start_mm - START_INSIDE_TOL_MM)
        return start, start_mm

    async def _recovery_failed(self, run, guard, clearance, error):
        run.phase = "aborting"
        run.aborted, run.reason = True, describe(error)
        try:
            held = await guard._cancel_hold()
            run.recovery = f"cancelled and hold stored at {clearance_mm(clearance, held.measured):.1f} mm"
        except Exception as stop_error:
            run.recovery = f"stop reported errors ({describe(stop_error)}); run python -m robot.stop_now --execute"
        self._log("abort", error=run.reason, recovery=run.recovery)
        self._log_hold(run, guard)

    async def _neutral(self, run):
        """Checked, slow return to neutral that works from inside the margin.

        The planned path may not go below min(margin, start - 0.5 mm); the measured guard aborts below
        min(abort threshold, start - 1 mm)."""
        s = run.settings
        clearance = self._clearance_for(s.geometry)
        daemon, monitor, guard = await self._session(run, clearance, s.margin_mm, s.abort_mm, s.monitor_only)
        try:
            async with monitor:
                self.monitor = monitor
                start, start_mm = await self._recovery_start(run, guard, monitor, clearance)
                guard.plan_threshold = min(s.margin_mm, start_mm - START_INSIDE_TOL_MM)
                try:
                    await guard.disable_offsets()
                    run.phase = "returning to neutral (slow)"
                    await guard.checked_goto(NEUTRAL)
                    self._log("completed")
                except Exception as e:
                    await self._recovery_failed(run, guard, clearance, e)
        finally:
            await daemon.__aexit__(None, None, None)

    async def _back_off(self, run, distance_mm):
        """Slow checked move along the contact normal: clearance may not drop below the start's (0.5 mm
        tolerance) on the planned path and must end higher."""
        s = run.settings
        clearance = self._clearance_for(s.geometry)
        from reachy_collision.kinematics import Kinematics

        # Build the models before telemetry starts: a slow first import would trip the 100 ms watchdog.
        contact = await asyncio.to_thread(self.contact_factory, s.geometry)
        kin = await asyncio.to_thread(Kinematics)
        daemon, monitor, guard = await self._session(run, clearance, s.margin_mm, s.abort_mm, s.monitor_only)
        try:
            async with monitor:
                self.monitor = monitor
                start, start_mm = await self._recovery_start(run, guard, monitor, clearance)
                _, normal = contact(start.measured.head, start.measured.body_yaw)
                target = back_off_target(start.measured, normal, distance_mm)
                end_mm = clearance_mm(clearance, target)
                self._log("back_off_plan", start_mm=start_mm, end_mm=end_mm, distance_mm=distance_mm,
                          normal_body=list(map(float, normal)), target=target.head.tolist())
                if end_mm < start_mm + distance_mm / 2:
                    raise SafetyError(f"back-off along the normal does not clear the shell "
                                      f"({start_mm:.1f} -> {end_mm:.1f} mm)")
                if not np.all(np.isfinite(kin.ik(target.head, target.body_yaw))):
                    raise SafetyError("back-off target is out of reach (no IK solution)")
                guard.plan_threshold = start_mm - START_INSIDE_TOL_MM
                try:
                    await guard.disable_offsets()
                    run.phase = f"backing off {distance_mm:g} mm (slow)"
                    await guard.checked_goto(target, reference=start)
                    self._log("completed", clearance_mm=clearance_mm(clearance, guard.check().measured))
                except Exception as e:
                    await self._recovery_failed(run, guard, clearance, e)
        finally:
            await daemon.__aexit__(None, None, None)


def sweeps_module():
    from demo import sweeps

    return sweeps


def git_rev():
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, capture_output=True,
                              text=True, timeout=2).stdout.strip() or None
    except Exception:
        return None


def checker_verdicts(names, geometry, loader=default_loader):
    """Offline checker verdict per move (plain move, checker default margin, retract poses allowed)."""
    from reachy_collision import Envelope
    from reachy_collision import check as ck
    from reachy_collision.kinematics import Kinematics

    env, kin, out = Envelope(geometry), Kinematics(), {}
    for name in names:
        try:
            r = ck.check(loader(name), geometry, allow_retract=True, env=env, kin=kin)
            out[name] = (r["verdict"], r["scenarios"][0].min_clearance_mm, r["margin_mm"])
        except Exception as e:
            out[name] = (f"error: {e}", math.nan, math.nan)
    return out
