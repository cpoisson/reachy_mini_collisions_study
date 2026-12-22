"""A7/S0 integration tests. Every network operation targets a loopback fake."""

import asyncio
from datetime import datetime, timezone
import io
import json
import os
from pathlib import Path
import pty
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from contextlib import redirect_stderr, redirect_stdout
from uuid import uuid4

from aiohttp import web
from aiohttp.test_utils import TestServer
import numpy as np
from scipy.spatial.transform import Rotation

from demo.play_filtered import check_plan, operator_keys, requested_speed_caps, run, stream
from demo.trajectory import SCHEMA, Trajectory, load
from robot.safety import Daemon, Guard, Monitor, SafetyError
from robot.safety.geometry import NEUTRAL, Target
from robot.safety.monitor import Sample, same_pose
from robot.stop_now import stop_now


class FakeDaemon:
    def __init__(self):
        self.events = []
        self.moves = []
        self.sending = True
        self.ws_available = True
        self.x = 0.003
        self.mode = "enabled"
        self.server = None
        self.fail_poll = False
        self.fail_preflight = False
        self.target_delay = 0
        self.head = np.eye(4)
        self.stream_hz = None
        self.clock_speed = 1.0
        self.wall_start = time.time()
        self.real_start = time.monotonic()
        self.sdk_failures = self.rest_stop_failures = 0
        self.sdk_delay = self.rest_stop_delay = 0
        self.reject_target = False
        self.active_goto = None
        self.saw_goto_running = False
        self.mode_change_on_tracking = False

    def update_goto(self):
        if self.active_goto is None:
            return
        uid, start, duration, a, b = self.active_goto
        t = min(1.0, (time.monotonic() - start) / duration)
        self.x = a + (b - a) * (10*t**3 - 15*t**4 + 6*t**5)
        if t == 1:
            self.moves.remove(uid)
            self.active_goto = None

    def state(self):
        self.update_goto()
        self.head[0, 3] = self.x
        timestamp = self.wall_start + (time.monotonic() - self.real_start) * self.clock_speed
        return {"head_pose": {"m": self.head.ravel().tolist()}, "body_yaw": 0.0,
                "antennas_position": [0.1, -0.2], "control_mode": self.mode,
                "head_joints": [0] * 7, "target_head_joints": [0] * 7,
                "timestamp": datetime.fromtimestamp(timestamp, timezone.utc).isoformat()}

    async def dispatch(self, request):
        path = request.path
        data = await request.json() if request.can_read_body else None
        self.events.append((request.method, path, data))
        if path == "/api/state/ws/full":
            if not self.ws_available:
                raise web.HTTPNotFound()
            self.frequency = self.stream_hz or float(request.query["frequency"])
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            loop = asyncio.get_running_loop()
            period = 1 / self.frequency
            next_frame = loop.time()
            while not ws.closed:
                if self.sending:
                    await ws.send_json(self.state())
                next_frame = max(next_frame + period, loop.time() + period / 2)
                try:
                    msg = await ws.receive(timeout=next_frame - loop.time())
                    if msg.type in (web.WSMsgType.CLOSE, web.WSMsgType.CLOSED, web.WSMsgType.ERROR):
                        break
                except TimeoutError:
                    pass  # The fake server's idle interval, not a telemetry error.
            return ws
        if path == "/ws/sdk":
            if self.sdk_delay:
                await asyncio.sleep(self.sdk_delay)
                raise web.HTTPServiceUnavailable()
            if self.sdk_failures:
                self.sdk_failures -= 1
                raise web.HTTPServiceUnavailable()
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            async for msg in ws:
                self.events.append(("WS", path, msg.json()))
            return ws
        if path == "/api/state/full":
            if self.fail_poll:
                await asyncio.sleep(0.120)
            return web.json_response(self.state())
        if path == "/api/move/running":
            self.update_goto()
            self.saw_goto_running |= self.active_goto is not None
            return web.json_response([{"uuid": m} for m in self.moves])
        if path == "/api/move/stop":
            if self.rest_stop_delay:
                await asyncio.sleep(self.rest_stop_delay)
                raise web.HTTPServiceUnavailable()
            if self.rest_stop_failures:
                self.rest_stop_failures -= 1
                raise web.HTTPServiceUnavailable()
            self.update_goto()
            self.moves.remove(data["uuid"])
            if self.active_goto and self.active_goto[0] == data["uuid"]:
                self.active_goto = None
            return web.json_response({"message": "stopped"})
        if path == "/api/move/set_target":
            if self.target_delay:
                await asyncio.sleep(self.target_delay)
            return web.json_response({"status": "ignored" if self.moves or self.reject_target else "ok"})
        if path == "/api/move/goto":
            uid = str(uuid4())
            self.moves.append(uid)
            self.active_goto = (uid, time.monotonic(), data["duration"], self.x, data["head_pose"]["m"][3])
            return web.json_response({"uuid": uid})
        if path == "/api/daemon/status":
            if self.fail_preflight:
                raise web.HTTPServiceUnavailable()
            return web.json_response({"version": "1.15.1", "state": "running"})
        if path == "/api/apps/current-app-status":
            return web.json_response(None)
        if path == "/api/motors/status":
            return web.json_response({"mode": self.mode})
        if path.startswith("/api/motors/set_mode/"):
            self.mode = path.rsplit("/", 1)[-1]
            return web.json_response({"mode": self.mode})
        if path.startswith("/api/media/"):
            if path == "/api/media/tracking/disable" and self.mode_change_on_tracking:
                self.mode = "disabled"
                await asyncio.sleep(0.030)
            return web.json_response({"status": "ok", "enabled": False})
        raise web.HTTPNotFound()

    async def __aenter__(self):
        app = web.Application()
        app.router.add_route("*", "/{tail:.*}", self.dispatch)
        self.server = TestServer(app)
        await self.server.start_server()
        self.url = str(self.server.make_url("/"))
        return self

    async def __aexit__(self, *exc):
        await self.server.close()


def discard(*args, **kwargs):
    pass


class SafetyTests(unittest.IsolatedAsyncioTestCase):
    async def fault(self, clearance, expected, *, stale=False):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            fake.sending = not stale
            async with Monitor(daemon, clearance, 8, discard) as monitor:
                with self.assertRaisesRegex(SafetyError, expected):
                    await asyncio.wait_for(monitor.ready(), 5)
                recovery = await Guard(daemon, monitor, asyncio.Event()).abort()
                self.assertIn("no retreat", recovery)
                posts = [path for meth, path, _ in fake.events if meth == "POST"]
                self.assertEqual(posts, ["/api/move/set_target"])
                self.assertIn(("WS", "/ws/sdk", {"type": "stop_move"}), fake.events)
        return monitor.fault

    async def test_stale(self):
        await self.fault(lambda *_: 30, "telemetry timeout", stale=True)

    async def test_stale_after_good_frames_stops_streaming(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            pose = np.eye(4)
            pose[0, 3] = fake.x
            frames = (Target(pose, 0), Target(pose, 0))
            trajectory = Trajectory("demo", "filtered", 1, (0, 1), frames)
            ticks = []

            def log(event, **details):
                ticks.append(details["tick"])
                fake.sending = False

            async with Monitor(daemon, lambda *_: 20, 8, discard) as monitor:
                guard = Guard(daemon, monitor, asyncio.Event())
                await guard.ready()
                with self.assertRaisesRegex(SafetyError, "stale|timeout"):
                    await stream(guard, trajectory, 1, log)
                self.assertIn("no retreat", await guard.abort())
            self.assertLessEqual(max(ticks), 6)

    async def test_skipped_ticks_and_ambiguous_write(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            fake.target_delay = 0.032
            pose = np.eye(4)
            pose[0, 3] = fake.x
            frames = (Target(pose, 0), Target(pose, 0))
            trajectory = Trajectory("demo", "filtered", 5, (0, 0.2), frames)
            ticks = []
            async with Monitor(daemon, lambda *_: 20, 8, discard) as monitor:
                guard = Guard(daemon, monitor, asyncio.Event())
                await guard.ready()
                await stream(guard, trajectory, 1, lambda event, **info: ticks.append(info))
                self.assertGreater(sum(t["skipped"] for t in ticks), 0)
                self.assertEqual(ticks[-1]["trajectory_s"], 0.2)
                fake.target_delay = 0.25  # well past the 150 ms ack timeout
                with self.assertRaises(TimeoutError):
                    await guard.target(frames[0])
                fake.target_delay = 0  # the safety hold itself gets a normal ack
                writes = sum(method == "POST" for method, _, _ in fake.events)
                self.assertIn("no retreat after an ambiguous command", await guard.abort())
                self.assertEqual(sum(method == "POST" for method, _, _ in fake.events), writes + 1)
                self.assertIn(("WS", "/ws/sdk", {"type": "stop_move"}), fake.events)

    def test_parse_orthonormality_tolerance(self):
        def raw(scale):
            m = np.eye(4)
            m[:3, :3] *= scale  # R^T R = scale^2 * I
            return {"head_pose": {"m": m.ravel().tolist()}, "body_yaw": 0.0, "antennas_position": [0, 0],
                    "head_joints": [0] * 7, "timestamp": datetime.now(timezone.utc).isoformat()}
        sample = Sample.parse(raw(1 + 2.5e-4), 0.0)  # ~5e-4 orthonormality error, float32-like
        r = sample.measured.head[:3, :3]
        np.testing.assert_allclose(r.T @ r, np.eye(3), atol=1e-9)  # re-orthonormalised
        with self.assertRaises(ValueError):
            Sample.parse(raw(1 + 2.5e-2), 0.0)  # ~5e-2 error

    def test_same_pose_arrival_gate(self):
        def at(x, deg=0.0, yaw_deg=0.0):
            head = np.eye(4)
            head[:3, :3] = Rotation.from_euler("z", deg, degrees=True).as_matrix()
            head[0, 3] = x
            return Target(head, np.radians(yaw_deg), [0.0, 0.0])
        base = at(0)
        self.assertTrue(same_pose(base, at(0.006, 4)))
        self.assertTrue(same_pose(base, Target(base.head, 0, [1.0, -1.0])))  # antennas ignored
        self.assertFalse(same_pose(base, at(0.010)))
        self.assertFalse(same_pose(base, at(0, 8)))
        self.assertFalse(same_pose(base, at(0, 0, 4)))

    async def test_clearance_threshold(self):
        await self.fault(lambda *_: 7, "measured clearance 7.000 mm")

    async def test_model_exception(self):
        def clearance(*_):
            raise RuntimeError("clearance crashed")
        self.assertIsInstance(await self.fault(clearance, "clearance crashed"), RuntimeError)

    async def test_cancel_before_hold_and_retreat_interior_rejected(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            uid = str(uuid4())
            fake.moves = [uid]

            def clearance(T, yaw):
                return 0 if 0.0009 <= T[0, 3] <= 0.0021 else 20

            async with Monitor(daemon, clearance, 8, discard) as monitor:
                await monitor.ready()
                recovery = await Guard(daemon, monitor, asyncio.Event()).abort()
                self.assertIn("retreat rejected", recovery)
                self.assertIn("segment rejected at 1/", recovery)
                self.assertGreaterEqual(monitor.rate, 50)
            stop = fake.events.index(("POST", "/api/move/stop", {"uuid": uid}))
            sdk_stop = fake.events.index(("WS", "/ws/sdk", {"type": "stop_move"}))
            hold_get = next(i for i, (_, path, _) in enumerate(fake.events) if path == "/api/state/full")
            hold, data = next((i, data) for i, (_, path, data) in enumerate(fake.events)
                              if path == "/api/move/set_target")
            self.assertLess(stop, sdk_stop)
            self.assertLess(sdk_stop, hold_get)
            self.assertLess(hold_get, hold)
            self.assertEqual(data["target_head_pose"]["m"][3], fake.x)
            self.assertEqual(data["target_antennas"], [0.1, -0.2])
            self.assertNotIn("/api/move/goto", [e[1] for e in fake.events])

    async def test_poll_only_for_missing_ws_and_has_deadline(self):
        async with FakeDaemon() as fake, Daemon(fake.url) as daemon:
            fake.ws_available = False
            fake.fail_poll = True
            async with Monitor(daemon, lambda *_: 20, 8, discard) as monitor:
                with self.assertRaisesRegex(SafetyError, "transport deadline"):
                    await asyncio.wait_for(monitor.ready(), 0.3)
            self.assertIn("/api/state/full", [e[1] for e in fake.events])

    async def test_read_only_preflight_and_stop(self):
        async with FakeDaemon() as fake, Daemon(fake.url) as daemon:
            result = await daemon.preflight()
            self.assertEqual(result["version"], "1.15.1")
            self.assertEqual(result["motor_mode"], "enabled")
            self.assertTrue(result["ready_except_tracking_wobble"])
            with self.assertRaisesRegex(RuntimeError, "require --execute"):
                await daemon.disable_tracking()
            with redirect_stdout(io.StringIO()):
                await stop_now(fake.url, "disabled", False)
            self.assertTrue(all(m == "GET" for m, _, _ in fake.events))

    async def test_independent_stop_never_sends_a_pose(self):
        async with FakeDaemon() as fake:
            fake.moves = [str(uuid4())]
            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                await stop_now(fake.url, "disabled", True)
            self.assertEqual(fake.mode, "disabled")
            self.assertEqual([path for meth, path, _ in fake.events if meth == "POST"],
                             ["/api/move/stop", "/api/motors/set_mode/disabled"])

    async def test_independent_stop_defaults_to_hold(self):
        async with FakeDaemon() as fake:
            fake.moves = [str(uuid4())]
            with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()):
                await stop_now(fake.url, execute=True)
            self.assertEqual(fake.mode, "enabled")
            posts = [(path, body) for method, path, body in fake.events if method == "POST"]
            self.assertEqual([path for path, _ in posts], ["/api/move/stop", "/api/move/set_target"])
            self.assertEqual(posts[1][1]["target_head_pose"]["m"][3], fake.x)

    async def test_independent_hold_requires_ack(self):
        async with FakeDaemon() as fake:
            fake.reject_target = True
            with redirect_stderr(io.StringIO()), self.assertRaisesRegex(ExceptionGroup, "cancel and hold failed") as exc:
                await stop_now(fake.url, execute=True)
            self.assertIn("target was not stored", str(exc.exception.exceptions[-1]))
            self.assertEqual(fake.mode, "enabled")

    async def test_operator_key_without_enter(self):
        stop = asyncio.Event()
        master, slave = pty.openpty()
        try:
            with os.fdopen(slave, "r") as terminal, patch("sys.stdin", terminal), operator_keys(stop):
                os.write(master, b"q")
                await asyncio.wait_for(stop.wait(), 0.3)
        finally:
            os.close(master)

    async def test_operator_stop_never_retreats(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            stop = asyncio.Event()
            async with Monitor(daemon, lambda *_: 20, 5, discard) as monitor:
                guard = Guard(daemon, monitor, stop)
                await guard.ready()
                stop.set()
                with self.assertRaisesRegex(SafetyError, "operator stop"):
                    await guard.target(NEUTRAL)
                self.assertIn("suppress", await guard.abort())
            posts = [path for meth, path, _ in fake.events if meth == "POST"]
            self.assertEqual(posts, ["/api/move/set_target"])

    async def test_retreat_succeeds_after_hold(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            fake.moves = [str(uuid4())]
            async with Monitor(daemon, lambda *_: 20, 5, discard) as monitor:
                guard = Guard(daemon, monitor, asyncio.Event())
                await guard.ready()
                self.assertIn("neutral retreat completed", await guard.abort())
            posts = [path for meth, path, _ in fake.events if meth == "POST"]
            self.assertEqual(posts, ["/api/move/stop", "/api/move/set_target", "/api/move/goto"])
            self.assertTrue(fake.saw_goto_running)
            self.assertAlmostEqual(fake.x, 0.0)

    async def test_entry_checks_planned_not_measured_margin(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            def clearance(T, yaw):
                return 6 if 0.001 <= T[0, 3] <= 0.002 else 20
            async with Monitor(daemon, clearance, 5, discard) as monitor:
                guard = Guard(daemon, monitor, asyncio.Event(), plan_threshold_mm=8)
                await guard.ready()
                with self.assertRaisesRegex(SafetyError, "segment rejected"):
                    await guard.checked_goto(NEUTRAL)
            self.assertFalse(any(m == "POST" for m, _, _ in fake.events))

    async def test_stable_entry_needs_fresh_samples(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            async with Monitor(daemon, lambda *_: 20, 5, discard) as monitor:
                guard = Guard(daemon, monitor, asyncio.Event())
                first = await guard.ready()
                later = await guard.stable_start()
                self.assertGreaterEqual(later.received - first.received, 0.05)
                fake.sending = False
                with self.assertRaisesRegex(SafetyError, "stale|timeout"):
                    await guard.checked_goto(NEUTRAL)
            self.assertFalse(any(m == "POST" for m, _, _ in fake.events))

    async def test_sdk_stop_failure_still_holds_then_reports(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            fake.sdk_failures = 3
            async with Monitor(daemon, lambda *_: 20, 5, discard) as monitor:
                guard = Guard(daemon, monitor, asyncio.Event())
                await guard.ready()
                with self.assertLogs("robot.safety.daemon", "WARNING") as retry, self.assertRaisesRegex(
                        ExceptionGroup, "hold stored; cancellation reported errors"):
                    await guard.abort()
            self.assertEqual(len(retry.records), 2)
            self.assertEqual(sum(p == "/ws/sdk" for _, p, _ in fake.events), 3)
            self.assertEqual([p for m, p, _ in fake.events if m == "POST"], ["/api/move/set_target"])

    async def test_rest_stop_retries_then_holds(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            fake.moves = [str(uuid4())]
            fake.rest_stop_failures = 2
            stop = asyncio.Event()
            async with Monitor(daemon, lambda *_: 20, 5, discard) as monitor:
                guard = Guard(daemon, monitor, stop)
                await guard.ready()
                stop.set()
                with self.assertLogs("robot.safety.daemon", "WARNING"):
                    self.assertIn("hold stored", await guard.abort())
            posts = [p for m, p, _ in fake.events if m == "POST"]
            self.assertEqual(posts, ["/api/move/stop"] * 3 + ["/api/move/set_target"])

    async def test_rest_move_remaining_blocks_hold(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            fake.moves = [str(uuid4())]
            fake.rest_stop_failures = 3
            async with Monitor(daemon, lambda *_: 20, 5, discard) as monitor:
                with self.assertLogs("robot.safety.daemon", "WARNING"), self.assertRaisesRegex(
                        ExceptionGroup, "cancel and hold failed") as exc:
                    await Guard(daemon, monitor, asyncio.Event()).abort()
                self.assertIn("REST moves still running, no hold sent", str(exc.exception.exceptions[-1]))
            self.assertEqual([p for m, p, _ in fake.events if m == "POST"], ["/api/move/stop"] * 3)

    async def test_cancel_retry_budget_on_slow_network(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            fake.moves = [str(uuid4())]
            fake.rest_stop_delay = fake.sdk_delay = 0.3
            start = time.monotonic()
            with self.assertLogs("robot.safety.daemon", "WARNING"), self.assertRaisesRegex(
                    ExceptionGroup, "failed after three attempts"):
                await daemon.cancel()
            self.assertLess(time.monotonic() - start, 0.55)
            self.assertEqual(sum(p == "/api/move/stop" for _, p, _ in fake.events), 3)
            self.assertEqual(sum(p == "/ws/sdk" for _, p, _ in fake.events), 3)

    async def test_low_rate_and_backlog(self):
        for config, reason in [(dict(stream_hz=35), "rate .* < 40"), (dict(clock_speed=0.5), "backlogged")]:
            with self.subTest(config=config):
                async with FakeDaemon() as fake, Daemon(fake.url) as daemon:
                    vars(fake).update(config)
                    async with Monitor(daemon, lambda *_: 20, 5, discard) as monitor:
                        with self.assertRaisesRegex(SafetyError, reason):
                            await asyncio.wait_for(monitor.ready(), 5)

    async def test_slow_clearance_fails_closed(self):
        asyncio.get_running_loop().slow_callback_duration = 0.2

        def slow(*_):
            time.sleep(0.11)
            return 20
        async with FakeDaemon() as fake, Daemon(fake.url) as daemon:
            async with Monitor(daemon, slow, 5, discard) as monitor:
                with self.assertRaisesRegex(SafetyError, "clearance check took 100 ms"):
                    await monitor.ready()
                self.assertIsNone(monitor.latest)

    async def test_motor_mode_change_blocks_next_offset_write(self):
        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            fake.mode_change_on_tracking = True
            async with Monitor(daemon, lambda *_: 20, 5, discard) as monitor:
                guard = Guard(daemon, monitor, asyncio.Event())
                await guard.ready()
                with self.assertRaisesRegex(SafetyError, "motor mode changed to disabled"):
                    await guard.disable_offsets()
            self.assertEqual([p for m, p, _ in fake.events if m == "POST"], ["/api/media/tracking/disable"])

    async def test_run_gates_on_preflight_tty_and_checked_plan(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "test.requested.json"
            path.write_text(json.dumps({"schema": SCHEMA, "move": "test", "source": "emotions",
                "kind": "requested", "known_hit": False, "filter": None, "rate_hz": 50,
                "frames": [{"t": 0, "head": np.eye(4).tolist(), "body_yaw": 0}]}), encoding="utf-8")
            for mode, tty, expected in [("disabled", True, "preflight refused"),
                                        ("enabled", False, "interactive TTY"),
                                        ("enabled", True, "frame 0 is below")]:
                with self.subTest(expected=expected):
                    async with FakeDaemon() as fake:
                        fake.mode = mode
                        args = SimpleNamespace(file=path, url=fake.url, execute=True, speed=0.25,
                                               log=Path(tmp) / "log.jsonl", plan_threshold_mm=8, abort_threshold_mm=5)
                        with patch("sys.stdin.isatty", return_value=tty), patch(
                                "demo.play_filtered.mesh_clearance", return_value=lambda *_: 0), redirect_stdout(io.StringIO()):
                            with self.assertRaisesRegex(SafetyError, expected):
                                await run(args)
                        self.assertTrue(all(m == "GET" for m, _, _ in fake.events))
                        self.assertFalse(args.log.exists())

    async def test_dry_run_reports_plan_on_preflight_503_without_writes(self):
        path = Path(__file__).resolve().parents[1] / "demo/s0/headbanger_combo.filtered.json"
        tmp = self.enterContext(tempfile.TemporaryDirectory())
        async with FakeDaemon() as fake:
            fake.fail_preflight = True
            log = Path(tmp) / "no-write.jsonl"
            args = SimpleNamespace(file=path, url=fake.url, execute=False, speed=0.25, log=log,
                                   plan_threshold_mm=8, abort_threshold_mm=5)
            with redirect_stdout(io.StringIO()) as output:
                self.assertEqual(await run(args), 1)
            self.assertIn("DRY RUN:", output.getvalue())
            self.assertIn("503", output.getvalue())
            self.assertIn("Offline plan accepted", output.getvalue())
            self.assertTrue(all(m == "GET" for m, _, _ in fake.events))
            self.assertFalse(log.exists())

    async def test_initial_goto_and_target_rate(self):
        a, b = np.eye(4), np.eye(4)
        a[0, 3], b[0, 3] = 0.003, 0.004
        frames = (Target(a, 0), Target(b, 0))
        traj = Trajectory("demo", "filtered", 1.0, (0.0, 1.0), frames)
        records = []

        def log(event, **details):
            records.append((event, details))

        async with FakeDaemon() as fake, Daemon(fake.url, execute=True) as daemon:
            async with Monitor(daemon, lambda *_: 20, 8, log) as monitor:
                guard = Guard(daemon, monitor, asyncio.Event())
                await guard.ready()
                await guard.disable_offsets()
                await guard.checked_goto(frames[0])
                await stream(guard, traj, 1.0, log)
            ticks = [d for e, d in records if e == "tick"]
            hz = (len(ticks) - 1) / (ticks[-1]["sent"] - ticks[0]["sent"])
            print(f"\nFake daemon: {hz:.2f} target Hz, {len(ticks)} stored, "
                  f"{sum(t['skipped'] for t in ticks)} skipped; telemetry {monitor.rate:.2f} Hz")
            self.assertGreaterEqual(hz, 45)
            self.assertEqual(ticks[-1]["trajectory_s"], 1.0)
            self.assertEqual(ticks[-1]["response"], {"status": "ok"})
            self.assertTrue(any(d["daemon_ik_joints"] == [0] * 7 for e, d in records if e == "state"))
            posts = [(path, body) for method, path, body in fake.events if method == "POST"]
            self.assertEqual([path for path, _ in posts[:4]], [
                "/api/media/tracking/disable", "/api/media/wobbling/disable", "/api/move/goto", "/api/move/set_target"])
            self.assertEqual(posts[2][1]["duration"], 3.0)
            self.assertTrue(fake.saw_goto_running)


class TrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.obj = {"schema": SCHEMA, "move": "dance2", "source": "emotions", "kind": "filtered",
                    "known_hit": True, "filter": {"margin_mm": 8, "geometry": "pollen-coarse",
                                                "geometry_hash": "test", "git": "test"}, "rate_hz": 50,
                    "frames": [{"t": t, "head": np.eye(4).tolist(), "body_yaw": 0, "antennas": None,
                                "modified": t == 0.02, "clearance_mm": 12.0} for t in (0, 0.02)]}

    def read(self, name=None):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / (name or f"{self.obj['move']}.{self.obj['kind']}.json")
            path.write_text(json.dumps(self.obj), encoding="utf-8")
            return load(path)

    def test_filtered_and_requested(self):
        self.assertEqual(self.read().duration, 0.02)
        self.obj.update(move="curious1", kind="requested", known_hit=False, filter=None)
        self.assertEqual(self.read().kind, "requested")

    def test_optimized_file_name_needs_a_method(self):
        with self.assertRaisesRegex(ValueError, "filename must agree"):
            self.read("dance2.optimized.json")
        self.obj["filter"]["method"] = "offline optimiser"
        self.assertEqual(self.read("dance2.optimized.json").kind, "filtered")
        self.obj["filter"]["method"] = ""
        with self.assertRaisesRegex(ValueError, "filter.method"):
            self.read("dance2.optimized.json")

    def test_refuses_hit_unfiltered_by_metadata_or_filename(self):
        with self.assertRaisesRegex(ValueError, "known hit"):
            self.read("dance2.unfiltered.json")
        self.obj.update(kind="requested", known_hit=False, filter=None)
        with self.assertRaisesRegex(ValueError, "known hit"):
            self.read()

    def test_fear1_stays_excluded_even_with_filtered_metadata(self):
        with self.assertRaisesRegex(ValueError, "fear1 is excluded"):
            self.read("fear1.filtered.json")
        self.obj.update(move="fear1", known_hit=False)
        with self.assertRaisesRegex(ValueError, "fear1 is excluded"):
            self.read()

    def test_known_hit_requires_modified_and_clearance_and_recomputes(self):
        frame = self.obj["frames"][1]
        frame["modified"] = False
        with self.assertRaisesRegex(ValueError, "modified: true"):
            self.read()
        frame["modified"] = True
        frame["clearance_mm"] = 7.9
        with self.assertRaisesRegex(ValueError, "requires clearance_mm"):
            self.read()
        del frame["clearance_mm"]
        with self.assertRaisesRegex(ValueError, "requires clearance_mm"):
            self.read()
        frame["clearance_mm"] = 100.0
        frame["head"][0][3] = 0.001
        traj = self.read()
        with self.assertRaisesRegex(SafetyError, "segment rejected"):
            check_plan(traj, lambda p, y: 7 if p[0, 3] else 20, 0.25, 8)

    def test_speed_caps_cover_translation_rotation_and_body_yaw(self):
        a, b = np.eye(4), np.eye(4)
        translation = b.copy()
        translation[0, 3] = 0.05
        rotation = b.copy()
        rotation[0, 0] = rotation[1, 1] = -1
        for label, target in [("translation", Target(translation, 0)), ("rotation", Target(rotation, 0)),
                              ("body-yaw", Target(b, 1))]:
            with self.subTest(label=label):
                trajectory = Trajectory("demo", "filtered", 50, (0, 0.02), (Target(a, 0), target))
                with self.assertRaisesRegex(SafetyError, f"{label} speed .* at 0.25×"):
                    check_plan(trajectory, lambda *_: 20, 0.25, 8)

    def test_relative_gate_rejects_jump_faster_than_requested_move(self):
        # 0.6 m/s at 1x: under the absolute anomaly guard, but 6x the requested move's own maximum.
        self.obj["frames"][1]["head"][0][3] = 0.012
        requested = json.loads(json.dumps(self.obj))
        requested.update(kind="requested", known_hit=False, move="curious1", filter=None)
        requested["frames"][1]["head"][0][3] = 0.002  # 0.1 m/s
        self.obj["move"] = "curious1"
        self.obj["known_hit"] = False
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "curious1.filtered.json"
            path.write_text(json.dumps(self.obj), encoding="utf-8")
            (Path(tmp) / "curious1.requested.json").write_text(json.dumps(requested), encoding="utf-8")
            caps = requested_speed_caps(path)
            self.assertAlmostEqual(caps[0], 0.1 * 1.25)
            check_plan(load(path), lambda *_: 20, 0.25, 8)  # passes the absolute guard alone
            with self.assertRaisesRegex(SafetyError, "frame 1: filtered translation speed .* exceeds 1.25x"):
                check_plan(load(path), lambda *_: 20, 0.25, 8, caps)
            os.remove(Path(tmp) / "curious1.requested.json")
            self.assertIsNone(requested_speed_caps(path))

    def test_anomaly_cap_rejects_jump_above_library_max(self):
        self.obj["frames"][1]["head"][0][3] = 0.04  # 2 m/s at 1x, above the library max x 1.1
        with self.assertRaisesRegex(SafetyError, "frame 1: translation speed .* at 0.25×"):
            check_plan(self.read(), lambda *_: 20, 0.25, 8)

    def test_provenance_rotation_and_cadence(self):
        filt = self.obj.pop("filter")
        self.obj["filter"] = None
        with self.assertRaises(ValueError):
            self.read()
        self.obj["filter"] = filt
        frame = self.obj["frames"][1]
        frame["head"][2][2] = -1
        with self.assertRaisesRegex(ValueError, "proper rigid"):
            self.read()
        frame["head"][2][2] = 1
        frame["t"] = 0.021
        with self.assertRaisesRegex(ValueError, "rate_hz"):
            self.read()
