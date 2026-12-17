"""safeshell as a reachy_mini daemon pose filter (E1, position (b): after tracking and wobble, before IK).

Needs the ``--pose-filter`` hook of ``upstream/daemon_pose_filter_hook.patch``::

    reachy-mini-daemon --pose-filter reachy_collision.daemon_hook:make_filter --pose-filter-mode log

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


def _build_native(profile: str, cfg: FilterConfig, max_queries: int):
    try:  # the packaged bridge (reachy-mini-safeshell)
        from ._native import build_filter  # type: ignore[import-not-found]
    except ImportError:  # the study repository: native/glue.py
        import importlib.util

        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "native", "glue.py")
        spec = importlib.util.spec_from_file_location("reachy_collision_glue", path)
        glue = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(glue)
        build_filter = glue.build_filter
    return build_filter(profile, cfg, max_queries=max_queries)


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
