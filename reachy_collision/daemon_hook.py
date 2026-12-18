"""safeshell as a reachy_mini daemon pose filter (E1, position (b): after tracking and wobble, before IK).

Needs the ``--pose-filter`` hook of ``upstream/daemon_pose_filter_hook.patch``::

    reachy-mini-daemon --pose-filter reachy_collision.daemon_hook:make_filter --pose-filter-mode log
    reachy-mini-daemon --pose-filter reachy_collision.daemon_hook:make_filter_v2_causal --pose-filter-mode log

Two factories (``FACTORIES``): "v1" (``make_filter``, below) and "v2-causal" (``make_filter_v2_causal``: the
native filter v2 in its causal mode, see the end of this module and docs/filter_v2.md "Native port").

The daemon calls the filter from its control-loop thread on every tick where it runs IK, with the final head
pose (target + tracking + speech offsets) and the requested body yaw. Each call is one step of the native v1
filter (``reachy_collision_native.Filter``): IK with automatic body yaw, joint limits, clearance, projection,
segment check and the gate, all in Rust, bounded by ``max_queries``. In "log" mode the daemon discards the
output; in "enforce" mode it sends it to IK.

Settings (environment, read once when the daemon starts the backend):

* ``SAFESHELL_PROFILE``: geometry profile, ``pollen-coarse`` (default) or ``rim60``. An unknown profile fails
  the daemon start: it never runs unprotected while enforcement was asked for.
* ``SAFESHELL_MARGIN_MM`` (default 5), ``SAFESHELL_MAX_QUERIES`` (default 256, the per-tick GJK budget).
* ``SAFESHELL_SUMMARY_S``: period of the INFO summary line (default 5 s, 0 to disable).

Not covered here: the joint-space paths (``set_target_head_joint_positions``, ``goto_joint_positions``, the
``set_head_joints`` command) do not go through IK, so they bypass this hook (position (c), see
docs/daemon_integration.md).
"""

from __future__ import annotations

import collections
import logging
import os
import time
from dataclasses import dataclass

import numpy as np

from .filter import FilterConfig

logger = logging.getLogger("reachy_collision.daemon_hook")

KNOWN_PROFILES = ("pollen-coarse", "rim60")
MODES = ("log", "enforce")
GAP_S = 0.1  # no call for this long (joint-space path, IK not run): reseed from the request


def _glue():
    """The bridge that builds the native objects: the packaged one (reachy-mini-safeshell), else native/glue.py."""
    try:
        from . import _native  # type: ignore[attr-defined]

        return _native
    except ImportError:  # the study repository
        import importlib.util

        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "native", "glue.py")
        spec = importlib.util.spec_from_file_location("reachy_collision_glue", path)
        glue = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(glue)
        return glue


def _build_native(profile: str, cfg: FilterConfig, max_queries: int):
    return _glue().build_filter(profile, cfg, max_queries=max_queries)


@dataclass
class HookTick:
    t: float  # daemon monotonic time
    cost_s: float  # whole call, Python included
    cls: str
    request_clearance_mm: float  # final daemon pose (with offsets), before the filter
    clearance_mm: float  # filter output
    modified: bool
    body_yaw_in: float
    body_yaw_out: float
    pose_in: np.ndarray
    pose_out: np.ndarray


class DaemonPoseFilter:
    """Callable ``(head_pose, body_yaw, now) -> (head_pose, body_yaw)`` for the daemon hook."""

    def __init__(self, mode: str = "log", profile: str = "pollen-coarse", margin_mm: float = 5.0,
                 max_queries: int = 256, history: int = 30_000, summary_s: float = 5.0):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        if profile not in KNOWN_PROFILES:
            raise ValueError(f"unknown geometry profile {profile!r} (known: {KNOWN_PROFILES})")
        self.mode, self.profile, self.margin_mm = mode, profile, margin_mm
        cfg = FilterConfig(margin_mm=margin_mm, mode=mode, rate_hz=50.0)
        self.native = _build_native(profile, cfg, max_queries)
        self.ticks: collections.deque[HookTick] = collections.deque(maxlen=history)
        self.calls = 0
        self.reseeds = 0
        self._last_now: float | None = None
        self._summary_s = summary_s
        self._summary_t = time.monotonic()
        self._summary_from = 0

    def __repr__(self) -> str:
        return f"safeshell v1 native ({self.profile}, {self.margin_mm:g} mm, {self.mode})"

    def __call__(self, pose, body_yaw, now):
        t0 = time.perf_counter()
        pose = np.asarray(pose, dtype=float)
        body_yaw = float(body_yaw)
        if self._last_now is None or now - self._last_now > GAP_S:
            # First call, or IK was not run for a while (joint-space command): the last output is stale.
            seed, _, _ = self.native.reachable_request(pose, body_yaw)
            self.native.reset(seed, body_yaw)
            self.reseeds += 1
        self._last_now = now
        out_pose, out_by, cls, _slack, flags = self.native.step(pose, body_yaw, now, None)
        last = self.native.last
        self.calls += 1
        self.ticks.append(HookTick(now, time.perf_counter() - t0, cls, float(last["request_clearance_mm"]),
                                   float(last["clearance_mm"]), "modified" in flags, body_yaw, float(out_by),
                                   pose, np.asarray(out_pose)))
        if self._summary_s and now - self._summary_t >= self._summary_s:
            self._log_summary(now)
        return out_pose, out_by

    def _log_summary(self, now: float) -> None:
        new = self.calls - self._summary_from
        recent = list(self.ticks)[-new:] if new else []
        self._summary_t, self._summary_from = now, self.calls
        if not recent:
            return
        cost = np.array([k.cost_s for k in recent]) * 1e6
        logger.info("safeshell %s: %d ticks, %d modified, min clearance in %.1f / out %.1f mm, cost p50 %.0f / "
                    "p99 %.0f / max %.0f us", self.mode, len(recent), sum(k.modified for k in recent),
                    min(k.request_clearance_mm for k in recent), min(k.clearance_mm for k in recent),
                    *np.percentile(cost, [50, 99]), cost.max())


def make_filter(mode: str = "log") -> DaemonPoseFilter:
    """Factory for ``--pose-filter reachy_collision.daemon_hook:make_filter`` (settings from the environment)."""
    f = DaemonPoseFilter(mode=mode,
                         profile=os.environ.get("SAFESHELL_PROFILE", "pollen-coarse"),
                         margin_mm=float(os.environ.get("SAFESHELL_MARGIN_MM", "5")),
                         max_queries=int(os.environ.get("SAFESHELL_MAX_QUERIES", "256")),
                         summary_s=float(os.environ.get("SAFESHELL_SUMMARY_S", "5")))
    logger.info("pose filter ready: %r", f)
    return f


# ------------------------------------------------------------------------------------------ filter v2, causal
class DaemonPoseFilterV2(DaemonPoseFilter):
    """Filter v2 in its causal mode (``reachy_collision_native.FilterV2.step``), same callable interface.

    Per tick: the lag model on the outputs already sent predicts the measured pose, the request is extrapolated
    over the horizon (no look-ahead input exists in the daemon), then the v2 gate (regional head margins on rim60
    + the exact head hull, rods with the approach-speed rule, speed rule, slide, bisection, hold). Bounded by a
    query cap and an optional deadline; a deadline overrun holds the last accepted output (three in a row latch
    until the next reseed). The retract-pose allowlist (G6) needs the move name, which the hook does not get.

    Settings: ``SAFESHELL_V2_CONFIG`` (parameter file, default reachy_collision/filter_v2_config.json),
    ``SAFESHELL_MAX_QUERIES`` (GJK calls per tick, default 600), ``SAFESHELL_DEADLINE_MS`` (default off),
    ``SAFESHELL_EXTRAPOLATE`` (velocity | accel | hold)."""

    def __init__(self, mode: str = "log", max_queries: int | None = 600, deadline_ms: float | None = None,
                 extrapolate: str = "velocity", config_path: str | None = None, history: int = 30_000,
                 summary_s: float = 5.0):
        if mode not in MODES:
            raise ValueError(f"mode must be one of {MODES}, got {mode!r}")
        from .filter_v2 import V2Config

        self.mode, self.profile, self.margin_mm = mode, "rim60", V2Config.from_file(config_path).head_target_mm
        cfg = V2Config.from_file(config_path, rate_hz=50.0)
        self.native = _glue().build_v2(cfg, causal=True, mode=mode, max_queries=max_queries,
                                       deadline_s=None if deadline_ms is None else deadline_ms * 1e-3,
                                       extrapolate=extrapolate)
        self.ticks = collections.deque(maxlen=history)
        self.calls = 0
        self.reseeds = 0
        self._last_now = None
        self._summary_s = summary_s
        self._summary_t = time.monotonic()
        self._summary_from = 0

    def __repr__(self) -> str:
        return f"safeshell v2 causal native (rim60 + rods, {self.mode})"

    def __call__(self, pose, body_yaw, now):
        t0 = time.perf_counter()
        pose = np.asarray(pose, dtype=float)
        body_yaw = float(body_yaw)
        if self._last_now is None or now - self._last_now > GAP_S:
            self.native.reset()  # the next step seeds from its request (history = that request held)
            self.reseeds += 1
        self._last_now = now
        out_pose, out_by, cls, _slack, flags = self.native.step(pose, body_yaw, now, None)
        last = self.native.last
        if last.get("error"):
            logger.warning("pose filter v2: %s (%s)", last["error"], ", ".join(flags))
        if self.mode == "enforce" and "no_safe_output" in flags:
            # no accepted output to hold (failed or unreachable seed, or a failure right after a reset): never
            # pass the request on; the daemon's hook turns this into an error and keeps the previous joints
            raise RuntimeError(f"safeshell v2: no safe output ({last.get('error') or ', '.join(flags)})")
        self.calls += 1
        self.ticks.append(HookTick(now, time.perf_counter() - t0, cls, float(last["request_head_mm"]),
                                   float(last["target_head_mm"]), "modified" in flags, body_yaw, float(out_by),
                                   pose, np.asarray(out_pose)))
        if self._summary_s and now - self._summary_t >= self._summary_s:
            self._log_summary(now)
        return out_pose, out_by


def make_filter_v2_causal(mode: str = "log") -> DaemonPoseFilterV2:
    """Factory for ``--pose-filter reachy_collision.daemon_hook:make_filter_v2_causal`` (environment settings)."""
    q = os.environ.get("SAFESHELL_MAX_QUERIES", "600")
    d = os.environ.get("SAFESHELL_DEADLINE_MS")
    f = DaemonPoseFilterV2(mode=mode, max_queries=None if q.lower() == "none" else int(q),
                           deadline_ms=float(d) if d else None,
                           extrapolate=os.environ.get("SAFESHELL_EXTRAPOLATE", "velocity"),
                           config_path=os.environ.get("SAFESHELL_V2_CONFIG"),
                           summary_s=float(os.environ.get("SAFESHELL_SUMMARY_S", "5")))
    logger.info("pose filter ready: %r", f)
    return f


FACTORIES = {"v1": make_filter, "v2-causal": make_filter_v2_causal}
