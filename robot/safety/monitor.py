"""Fail-closed measured-state watchdog and controlled recovery."""

import asyncio
from collections import deque
from contextlib import suppress
from dataclasses import dataclass
from datetime import datetime
import math

import numpy as np
from scipy.spatial.transform import Rotation

from .daemon import STATE, STALE_S, ProtocolError
from .geometry import NEUTRAL, S0_MARGIN_MM, Segment, Target, clearance_mm, matrix, number, vector


MIN_TELEMETRY_HZ = 40


class SafetyError(RuntimeError):
    pass


class PathRejected(SafetyError):
    pass


@dataclass(frozen=True)
class Sample:
    measured: Target
    state: dict
    received: float
    source_time: float

    @classmethod
    def parse(cls, raw, received):
        rows = vector(raw["head_pose"]["m"], 16, "measured head matrix")
        # The daemon streams the measured pose in float32 from forward kinematics, so its rotation
        # is orthonormal only to ~1e-4. Accept 1e-3 and re-orthonormalise; a real fault is far larger.
        measured = matrix([list(rows[i:i + 4]) for i in range(0, 16, 4)], rotation_atol=1e-3)
        u, _, vt = np.linalg.svd(measured[:3, :3])
        measured[:3, :3] = u @ vt
        target = Target(measured,
                        number(raw["body_yaw"], "measured body_yaw"),
                        vector(raw["antennas_position"], 2, "measured antennas"))
        vector(raw["head_joints"], 7, "measured joints")
        ik_joints = raw.get("target_head_joints")
        if ik_joints is not None:
            vector(ik_joints, 7, "daemon IK joints")
        timestamp = datetime.fromisoformat(raw["timestamp"])
        if timestamp.utcoffset() is None:
            raise ProtocolError("state timestamp has no timezone")
        return cls(target, raw, received, timestamp.timestamp())


def same_pose(a, b):
    """Measured arrival/reseed gate: 8 mm, 6° head, 3° body yaw.

    The real robot holds a static error of a few degrees (about 3-4° and 3-6 mm on the head, mostly a z sag, and 10° on the
    antennas at rest, measured on the 1.15.1 unit), so a 1 mm / 1° gate never closes. This gate is
    not what keeps the head off the shell: the live clearance check on measured poses does that.
    Antennas are ignored; they cannot reach the shell.
    """
    return (np.linalg.norm(a.head[:3, 3] - b.head[:3, 3]) <= 0.008
            and Rotation.from_matrix(a.head[:3, :3].T @ b.head[:3, :3]).magnitude() <= math.radians(6)
            and abs(a.body_yaw - b.body_yaw) <= math.radians(3))


async def cancel_and_hold(daemon, *, newer_than=None):
    """Cancel first, then attempt an acknowledged hold unless REST moves remain."""
    errors = []
    try:
        await daemon.cancel()
    except Exception as e:
        errors.append(e)
    try:
        running = await daemon.running()
    except Exception as e:
        errors.append(e)
        running = []  # Still try hold: active backend moves cannot ACK a hold.
    if running:
        errors.append(SafetyError(f"REST moves still running, no hold sent: {running}"))
        raise ExceptionGroup("cancel and hold failed", errors)
    try:
        raw = await daemon.request("GET", STATE, timeout=STALE_S)
        sample = Sample.parse(raw, asyncio.get_running_loop().time())
        if sample.state["control_mode"] != "enabled":
            raise SafetyError(f"motor mode is {sample.state['control_mode']}; torque hold unavailable")
        if newer_than is not None and sample.source_time <= newer_than:
            raise SafetyError("hold measurement is not newer than the monitored state")
        # A safety hold is a single write, not bound by the playback tick budget.
        await daemon.set_target(sample.measured, timeout=0.15)  # Requires daemon status == ok.
    except Exception as e:
        errors.append(e)
        raise ExceptionGroup("cancel and hold failed", errors) from None
    if errors:
        raise ExceptionGroup("measured hold stored; cancellation reported errors", errors)
    return sample


class Monitor:
    def __init__(self, daemon, clearance, threshold_mm, log, *, first_sample_s=STALE_S):
        self.daemon, self.clearance = daemon, clearance
        self.threshold = number(threshold_mm, "clearance threshold")
        self.log = log
        self.latest = None
        self.fault = None
        self.changed = asyncio.Event()
        self.failed = asyncio.Event()
        self.rate = None
        self.loop = asyncio.get_running_loop()
        self.first_sample_s = first_sample_s  # connection setup allowance before the first state; no writes yet

    async def __aenter__(self):
        self.task = asyncio.create_task(self._run())
        return self

    async def __aexit__(self, *exc):
        self.task.cancel()
        with suppress(asyncio.CancelledError):
            await self.task

    def check(self):
        if self.fault is not None:
            raise SafetyError(f"telemetry fault: {type(self.fault).__name__}: {self.fault}") from self.fault
        if self.latest is None or self.loop.time() - self.latest.received > STALE_S:
            raise SafetyError("telemetry stale (>100 ms without a valid measured pose)")
        return self.latest

    async def ready(self):
        while self.rate is None:
            if self.fault is not None:
                self.check()
            self.changed.clear()
            await self.changed.wait()
        return self.check()

    async def _run(self):
        times = deque()
        deadline = self.loop.time() + self.first_sample_s
        best_offset = math.inf
        states = self.daemon.states()
        try:
            while True:
                remaining = deadline - self.loop.time()
                if remaining <= 0:
                    raise SafetyError("telemetry stale (>100 ms)")
                try:
                    async with asyncio.timeout(remaining):
                        raw = await anext(states)
                except TimeoutError as e:
                    raise SafetyError("telemetry timeout (stale or transport deadline)") from e
                now = self.loop.time()
                if now > deadline:
                    raise SafetyError("telemetry arrived after the 100 ms deadline")
                s = Sample.parse(raw, now)
                offset = now - s.source_time
                best_offset = min(best_offset, offset)
                if offset - best_offset > STALE_S or (self.latest and s.source_time <= self.latest.source_time):
                    raise SafetyError("telemetry timestamp stalled or frames backlogged")
                if s.state["control_mode"] != "enabled":
                    raise SafetyError(f"motor mode changed to {s.state['control_mode']}")
                mm = clearance_mm(self.clearance, s.measured)
                if self.loop.time() - now >= STALE_S:
                    raise SafetyError("telemetry stale: measured clearance check took 100 ms or more")
                self.log("state", received=now, clearance_mm=mm, measured=s.state,
                         daemon_ik_joints=s.state.get("target_head_joints"))
                if mm < self.threshold:
                    raise SafetyError(f"measured clearance {mm:.3f} mm < {self.threshold:g} mm")
                self.latest = s
                deadline = now + STALE_S
                times.append(now)
                while len(times) > 2 and now - times[1] >= 0.5:
                    times.popleft()
                if now - times[0] >= 0.5:
                    self.rate = (len(times) - 1) / (now - times[0])
                    # The daemon control loop itself runs at about 48.8 Hz (measured), so it can't
                    # publish 50 Hz. 40 Hz still gives a sample every 25 ms; the 100 ms stale
                    # watchdog stays the hard limit.
                    if self.rate < MIN_TELEMETRY_HZ:
                        raise SafetyError(f"telemetry rate {self.rate:.1f} Hz < {MIN_TELEMETRY_HZ} Hz")
                self.changed.set()
        except Exception as e:
            self.fault = e   # Latch before potentially blocking socket cleanup.
            self.failed.set()
            self.changed.set()
        finally:
            try:
                await states.aclose()
            except Exception as e:
                if self.fault is None:
                    raise
                raise ExceptionGroup("telemetry fault and stream close failure", [self.fault, e]) from None


class Guard:
    def __init__(self, daemon, monitor, operator_stop, *, plan_threshold_mm=S0_MARGIN_MM):
        self.daemon, self.monitor, self.operator_stop = daemon, monitor, operator_stop
        self.plan_threshold = number(plan_threshold_mm, "planned-path threshold")
        self.uncertain_command = False
        self.held = None  # the measured sample used as the last hold target

    def check(self):
        if self.operator_stop.is_set():
            raise SafetyError("operator stop")
        return self.monitor.check()

    async def ready(self):
        # Wake promptly on operator input even during the initial rate window.
        async with asyncio.TaskGroup() as group:
            ready = group.create_task(self.monitor.ready())
            stop = group.create_task(self.operator_stop.wait())
            _, pending = await asyncio.wait((ready, stop), return_when=asyncio.FIRST_COMPLETED)
            for task in pending:
                task.cancel()
        return self.check()

    async def wait(self, duration):
        loop = self.monitor.loop
        until = loop.time() + duration
        sample = self.check()
        if until <= loop.time():
            return sample
        stop = asyncio.create_task(self.operator_stop.wait())
        failed = asyncio.create_task(self.monitor.failed.wait())
        try:
            while loop.time() < until:
                timeout = min(until, sample.received + STALE_S) - loop.time()
                await asyncio.wait((stop, failed), timeout=max(0, timeout), return_when=asyncio.FIRST_COMPLETED)
                sample = self.check()
            return sample
        finally:
            for task in (stop, failed):
                task.cancel()
            for task in (stop, failed):
                with suppress(asyncio.CancelledError):
                    await task

    async def _write(self, send, *args):
        self.check()
        self.uncertain_command = True
        response = await send(*args)
        self.uncertain_command = False
        self.check()
        return response

    async def target(self, target):
        return await self._write(self.daemon.set_target, target)

    async def disable_offsets(self):
        await self._write(self.daemon.disable_tracking)
        await self._write(self.daemon.disable_wobble)

    async def stable_start(self, reference=None):
        """Require fresh telemetry spanning 50 ms without a material pose change."""
        start = self.check()
        anchor = start
        until = self.monitor.loop.time() + 0.5
        while self.monitor.loop.time() < until:
            s = await self.wait(0.01)
            if s.source_time <= start.source_time:
                continue
            if not same_pose(s.measured, anchor.measured):
                anchor = s
            if reference is not None and not same_pose(s.measured, reference.measured):
                anchor = s
                continue
            if s.received - anchor.received >= 0.05 and (reference is None or s.source_time > reference.source_time):
                return s
        raise PathRejected("no stable fresh sample for the checked goto")

    async def checked_goto(self, target, *, reference=None, min_duration=3.0, peak_m_s=0.01, peak_rad_s=math.radians(15)):
        s = await self.stable_start(reference)
        path = Segment(s.measured, target)
        try:
            path.check(self.monitor.clearance, self.plan_threshold)
        except ValueError as e:
            raise PathRejected(str(e)) from e
        # Limit the planned minjerk peak (1.875x mean), not just its duration.
        a, b = s.measured, target
        travel = np.linalg.norm(a.head[:3, 3] - b.head[:3, 3])
        antenna_travel = 0 if b.antennas is None else max(abs(x - y) for x, y in zip(a.antennas, b.antennas))
        # min_duration only shortens short moves; the peak-speed bounds (default 10 mm/s, 15 deg/s) still apply.
        duration = max(min_duration, 1.875 * travel / peak_m_s,
                       1.875 * max(path.angle, abs(a.body_yaw - b.body_yaw), antenna_travel) / peak_rad_s)
        if duration > 45:
            raise SafetyError("checked goto would take more than 45 s")
        move = await self._write(self.daemon.goto, target, duration)
        loop = self.monitor.loop
        earliest = loop.time() + duration
        until = earliest + 3.0  # the daemon can report the goto as running a little past its duration
        poll_at = loop.time()
        while loop.time() < until:
            await self.wait(0.02)
            if loop.time() >= poll_at:
                running = await self.daemon.running()
                poll_at = loop.time() + 0.10
                sample = self.check()
                if running and running != [move]:
                    raise SafetyError(f"unexpected REST moves during goto: {running}")
                if loop.time() >= earliest and not running and same_pose(sample.measured, target):
                    return sample
        raise SafetyError(f"checked goto {move} did not reach its target")

    async def _cancel_hold(self):
        before = self.monitor.latest
        self.held = await cancel_and_hold(self.daemon, newer_than=before.source_time if before else None)
        return self.held

    async def abort(self):
        """Cancel, hold, and retreat only if the monitor and checked path permit it."""
        held = await self._cancel_hold()
        if self.uncertain_command:
            return "cancelled and hold stored; no retreat after an ambiguous command result"
        if self.operator_stop.is_set():
            return "cancelled and hold stored; operator stop suppresses automatic retreat"
        if self.monitor.fault is not None:
            return f"cancelled and hold stored; no retreat after telemetry fault: {self.monitor.fault}"
        try:
            await self.checked_goto(NEUTRAL, reference=held)
        except PathRejected as e:
            return f"cancelled and hold stored; retreat rejected: {e}"
        except Exception as e:
            try:
                await self._cancel_hold()
            except Exception as stop_error:
                raise ExceptionGroup("retreat failed and follow-up stop failed", [e, stop_error]) from None
            raise SafetyError(f"retreat failed; cancelled again and hold stored: {e}") from e
        return "cancelled, hold stored and checked neutral retreat completed"
