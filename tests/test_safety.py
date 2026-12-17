"""A7/S0 integration tests. Every network operation targets a loopback fake."""

import asyncio
from datetime import datetime, timezone
import io
import json
from pathlib import Path
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from uuid import uuid4

from aiohttp import web
from aiohttp.test_utils import TestServer
import numpy as np

from demo.play_filtered import stream
from demo.trajectory import SCHEMA, Trajectory, load
from safety import Daemon, Guard, Monitor, SafetyError
from safety.geometry import Target
from stop_now import stop_now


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
        self.target_delay = 0
        self.head = np.eye(4)

    def state(self):
        self.head[0, 3] = self.x
        return {"head_pose": {"m": self.head.ravel().tolist()}, "body_yaw": 0.0,
                "antennas_position": [0.1, -0.2], "control_mode": self.mode,
                "head_joints": [0] * 7, "target_head_joints": [0] * 7,
                "timestamp": datetime.now(timezone.utc).isoformat()}

    async def dispatch(self, request):
        path = request.path
        data = await request.json() if request.can_read_body else None
        self.events.append((request.method, path, data))
        if path == "/api/state/ws/full":
            if not self.ws_available:
                raise web.HTTPNotFound()
            self.frequency = float(request.query["frequency"])
            ws = web.WebSocketResponse()
            await ws.prepare(request)
            while not ws.closed:
                if self.sending:
                    await ws.send_json(self.state())
                try:
                    msg = await ws.receive(timeout=1 / self.frequency)
                    if msg.type in (web.WSMsgType.CLOSE, web.WSMsgType.CLOSED, web.WSMsgType.ERROR):
                        break
                except TimeoutError:
                    pass  # The fake server's idle interval, not a telemetry error.
            return ws
        if path == "/ws/sdk":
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
            return web.json_response([{"uuid": m} for m in self.moves])
        if path == "/api/move/stop":
            self.moves.remove(data["uuid"])
            return web.json_response({"message": "stopped"})
        if path == "/api/move/set_target":
            if self.target_delay:
                await asyncio.sleep(self.target_delay)
            return web.json_response({"status": "ignored" if self.moves else "ok"})
        if path == "/api/move/goto":
            self.x = data["head_pose"]["m"][3]
            return web.json_response({"uuid": str(uuid4())})
        if path == "/api/daemon/status":
            return web.json_response({"version": "1.15.1", "state": "running"})
        if path == "/api/apps/current-app-status":
            return web.json_response(None)
        if path == "/api/motors/status":
            return web.json_response({"mode": self.mode})
        if path.startswith("/api/motors/set_mode/"):
            self.mode = path.rsplit("/", 1)[-1]
            return web.json_response({"mode": self.mode})
        if path.startswith("/api/media/"):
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
                    await asyncio.wait_for(monitor.ready(), 0.8)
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
                fake.target_delay = 0.12
                with self.assertRaises(TimeoutError):
                    await guard.target(frames[0])
                writes = sum(method == "POST" for method, _, _ in fake.events)
                with self.assertRaisesRegex(SafetyError, "command result uncertain"):
                    await guard.abort()
                self.assertEqual(sum(method == "POST" for method, _, _ in fake.events), writes)
                self.assertIn(("WS", "/ws/sdk", {"type": "stop_move"}), fake.events)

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
                await daemon.disable_offsets()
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
                await daemon.disable_offsets()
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
            self.assertEqual([x[1] for x in fake.events if x[0] == "POST"][:4], [
                "/api/media/tracking/disable", "/api/media/wobbling/disable", "/api/move/goto", "/api/move/set_target"])


class TrajectoryTests(unittest.TestCase):
    def setUp(self):
        self.obj = {"schema": SCHEMA, "move": "fear1", "source": "emotions", "kind": "filtered",
                    "known_hit": True, "filter": {"margin_mm": 8, "geometry": "pollen-coarse",
                                                "geometry_hash": "test", "git": "test"}, "rate_hz": 50,
                    "frames": [{"t": t, "head": np.eye(4).tolist(), "body_yaw": 0, "antennas": None}
                               for t in (0, 0.02)]}

    def read(self, name):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / name
            path.write_text(json.dumps(self.obj), encoding="utf-8")
            return load(path)

    def test_filtered_and_requested(self):
        self.assertEqual(self.read("fear1.filtered.json").duration, 0.02)
        self.obj.update(move="curious1", kind="requested", known_hit=False, filter=None)
        self.assertEqual(self.read("curious1.requested.json").kind, "requested")

    def test_refuses_hit_unfiltered_by_metadata_or_filename(self):
        with self.assertRaisesRegex(ValueError, "known hit"):
            self.read("fear1.unfiltered.json")
        self.obj.update(kind="requested", known_hit=False, filter=None)
        with self.assertRaisesRegex(ValueError, "known hit"):
            self.read("fear1.requested.json")

    def test_provenance_rotation_and_cadence(self):
        filt = self.obj.pop("filter")
        self.obj["filter"] = None
        with self.assertRaises(ValueError):
            self.read("fear1.filtered.json")
        self.obj["filter"] = filt
        frame = self.obj["frames"][1]
        frame["head"][2][2] = -1
        with self.assertRaisesRegex(ValueError, "proper rigid"):
            self.read("fear1.filtered.json")
        frame["head"][2][2] = 1
        frame["t"] = 0.021
        with self.assertRaisesRegex(ValueError, "rate_hz"):
            self.read("fear1.filtered.json")
