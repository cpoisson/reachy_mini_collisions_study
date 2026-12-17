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
from .geometry import NEUTRAL, Segment, Target, clearance_mm, matrix, number, vector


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
        target = Target(matrix([list(rows[i:i + 4]) for i in range(0, 16, 4)]),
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
    """Measured arrival/reseed gate: 1 mm, 1° head/body, 2° antennas if requested."""
    return (np.linalg.norm(a.head[:3, 3] - b.head[:3, 3]) <= 0.001
            and Rotation.from_matrix(a.head[:3, :3].T @ b.head[:3, :3]).magnitude() <= math.radians(1)
            and abs(a.body_yaw - b.body_yaw) <= math.radians(1)
            and (b.antennas is None or all(abs(x - y) <= math.radians(2) for x, y in zip(a.antennas, b.antennas))))


class Monitor:
    def __init__(self, daemon, clearance, threshold_mm, log):
        self.daemon, self.clearance = daemon, clearance
        self.threshold = number(threshold_mm, "clearance threshold")
        self.log = log
        self.latest = None
        self.fault = None
        self.changed = asyncio.Event()
        self.rate = None
        self.loop = asyncio.get_running_loop()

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
        deadline = self.loop.time() + STALE_S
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
                    if self.rate < 50:
                        raise SafetyError(f"telemetry rate {self.rate:.1f} Hz < 50 Hz")
                self.changed.set()
        except Exception as e:
            self.fault = e   # Latch before potentially blocking socket cleanup.
            self.changed.set()
        finally:
            try:
                await states.aclose()
            except Exception as e:
                if self.fault is None:
                    raise
                raise ExceptionGroup("telemetry fault and stream close failure", [self.fault, e]) from None


class Guard:
    def __init__(self, daemon, monitor, operator_stop):
        self.daemon, self.monitor, self.operator_stop = daemon, monitor, operator_stop
        self.uncertain_command = False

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
        try:
            await asyncio.wait_for(self.operator_stop.wait(), timeout=max(0, duration))
        except TimeoutError:
            pass
        return self.check()

    async def _write(self, send, *args):
        self.check()
        self.uncertain_command = True
        response = await send(*args)
        self.uncertain_command = False
        self.check()
        return response

    async def target(self, target):
        return await self._write(self.daemon.set_target, target)

    async def checked_goto(self, target):
        s = self.check()
        path = Segment(s.measured, target)
        try:
            path.check(self.monitor.clearance, self.monitor.threshold)
        except ValueError as e:
            raise PathRejected(str(e)) from e
        # Limit the planned minjerk peak (1.875x mean), not just its duration.
        a, b = s.measured, target
        travel = np.linalg.norm(a.head[:3, 3] - b.head[:3, 3])
        antenna_travel = 0 if b.antennas is None else max(abs(x - y) for x, y in zip(a.antennas, b.antennas))
        duration = max(3.0, 1.875 * travel / 0.01,
                       1.875 * max(path.angle, abs(a.body_yaw - b.body_yaw), antenna_travel) / math.radians(15))
        if duration > 45:
            raise SafetyError("checked goto would take more than 45 s")
        move = await self._write(self.daemon.goto, target, duration)
        loop = self.monitor.loop
        earliest = loop.time() + duration
        until = earliest + 1.0
        while loop.time() < until:
            sample = await self.wait(0.02)
            if loop.time() >= earliest and same_pose(sample.measured, target):
                running = await self.daemon.running()
                if not running:
                    return self.check()
                if running != [move]:
                    raise SafetyError(f"unexpected REST moves during goto: {running}")
        raise SafetyError(f"checked goto {move} did not reach its target")

    async def _cancel_hold(self):
        await self.daemon.cancel()             # Always first, before even reading the hold pose.
        if self.uncertain_command:
            raise SafetyError("command result uncertain; no hold/retreat; use independent stop")
        loop = self.monitor.loop
        before = self.monitor.latest
        raw = await self.daemon.request("GET", STATE, timeout=0.05)
        s = Sample.parse(raw, loop.time())
        if s.state["control_mode"] != "enabled":
            raise SafetyError(f"motor mode is {s.state['control_mode']}; no hold/retreat")
        if before and s.source_time <= before.source_time:
            raise SafetyError("hold measurement is not newer than the monitored state")
        await self.daemon.set_target(s.measured)
        return s

    async def abort(self):
        """Cancel, hold, and retreat only if the monitor and checked path permit it."""
        held = await self._cancel_hold()
        if self.operator_stop.is_set():
            return "cancelled and hold stored; operator stop suppresses automatic retreat"
        if self.monitor.fault is not None:
            return f"cancelled and hold stored; no retreat after telemetry fault: {self.monitor.fault}"
        # Wait for the stream to see a fresh post-hold sample before reseeding.
        deadline = self.monitor.loop.time() + STALE_S
        while self.monitor.loop.time() < deadline:
            try:
                s = await self.wait(0.01)
            except SafetyError as e:
                return f"cancelled and hold stored; no retreat: {e}"
            if s.source_time > held.source_time and same_pose(s.measured, held.measured):
                break
        else:
            return "cancelled and hold stored; no stable fresh retreat start"
        try:
            await self.checked_goto(NEUTRAL)
        except PathRejected as e:
            return f"cancelled and hold stored; retreat rejected: {e}"
        except Exception as e:
            try:
                await self._cancel_hold()
            except Exception as stop_error:
                raise ExceptionGroup("retreat failed and follow-up stop failed", [e, stop_error]) from None
            raise SafetyError(f"retreat failed; cancelled again and hold stored: {e}") from e
        return "cancelled, hold stored and checked neutral retreat completed"
