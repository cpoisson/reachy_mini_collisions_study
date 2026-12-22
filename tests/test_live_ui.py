"""Live UI logic against the loopback fake daemon of test_safety (no robot, no network beyond loopback)."""

import asyncio
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_safety import FakeDaemon  # noqa: E402

from demo.live_core import Controller, LiveRun, Settings, announcement, describe  # noqa: E402
from reachy_collision.moves import Trajectory  # noqa: E402
from robot.safety import SafetyError  # noqa: E402


def synthetic(name, seconds=1.0):
    """A small x sweep from the fake daemon's resting pose (x = 3 mm), 50 Hz."""
    t = np.arange(0, seconds + 1e-9, 0.02)
    head = np.repeat(np.eye(4)[None], len(t), axis=0)
    head[:, 0, 3] = 0.003 + 0.001 * t / seconds
    return Trajectory(name, "emotions", t, head, np.zeros(len(t)), [[0.0, 0.0]] * len(t))


class LiveBase(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.said = []
        self.seconds = 1.0
        self.clearance = None  # None: real geometry
        factory = (lambda g: self.clearance if self.clearance else __import__(
            "demo.live_core", fromlist=["default_clearance"]).default_clearance(g))
        self.c = Controller("http://127.0.0.1:9", log_dir=self.tmp / "logs", labels_path=self.tmp / "labels.jsonl",
                            loader=lambda name: synthetic(name, self.seconds), clearance_factory=factory,
                            announce=self.said.append, optimized_dir=self.tmp)  # no repository files
        self.addCleanup(self.c.close)
        self.fake = FakeDaemon()
        asyncio.run_coroutine_threadsafe(self.fake.__aenter__(), self.c.loop).result(5)
        self.addCleanup(lambda: asyncio.run_coroutine_threadsafe(self.fake.__aexit__(), self.c.loop).result(5))
        self.c.url = self.fake.url

    def play(self, **kw):
        run = self.c.start(Settings(**kw))
        self.c.wait(40)
        return run

    def events(self, run):
        return [json.loads(line) for line in run.log_path.read_text().splitlines()]

    def posts(self):
        return [p for m, p, _ in self.fake.events if m == "POST"]

    def wait_phase(self, run, phase, timeout=20):
        until = time.monotonic() + timeout
        while run.phase != phase:
            self.assertLess(time.monotonic(), until, f"stuck in {run.phase}")
            self.assertFalse(run.done, run.reason)
            time.sleep(0.02)

class LiveControllerTests(LiveBase):
    def test_filter_on_native_and_python(self):
        for native in (True, False):
            with self.subTest(native=native):
                self.c.use_native = native
                self.fake.events.clear()
                run = self.play(move="curious1", filter_on=True, geometry="pollen-coarse", margin_mm=8, speed=1.0)
                self.assertFalse(run.aborted, run.reason)
                self.assertTrue(run.log_path.name.endswith("_curious1_on.jsonl"))
                ev = self.events(run)
                names = [e["event"] for e in ev]
                self.assertEqual(names[0], "settings")
                self.assertEqual(ev[0]["margin_mm"], 8)
                plan = next(e for e in ev if e["event"] == "plan")
                self.assertEqual(plan["backend"], "native (Rust)" if native else "Python")
                self.assertEqual(plan["modified"], 0)
                self.assertIn("completed", names)
                self.assertEqual(names[-1], "summary")
                self.assertEqual(self.posts()[:3], ["/api/media/tracking/disable", "/api/media/wobbling/disable",
                                                    "/api/move/goto"])
                self.assertGreaterEqual(self.posts().count("/api/move/set_target"), 50)
                self.assertGreater(run.summary["min_measured_mm"], 15)
        self.assertEqual(self.said[0], "curious, filtered, 8 millimetres, full speed, abort at 5")

    def test_known_hit_gate(self):
        hit = Settings(move="dying1", filter_on=False)
        self.assertIn("accept", self.c.gate(hit))
        with self.assertRaisesRegex(SafetyError, "accept a possible contact"):
            self.c.start(hit)
        self.assertEqual(self.fake.events, [])
        self.assertFalse((self.tmp / "logs").exists() and any((self.tmp / "logs").iterdir()))
        self.assertIsNone(self.c.gate(Settings(move="dying1", filter_on=True)))
        self.assertIsNone(self.c.gate(Settings(move="dying1", filter_on=False, accept_contact=True)))
        self.assertIsNone(self.c.gate(Settings(move="irritated2", filter_on=False)))
        self.assertIn("accept", self.c.gate(Settings(move="fear1", filter_on=True)))  # excluded from S0
        # A live contact label makes a move a known hit.
        self.c.labels_path.write_text(json.dumps({"move": "irritated2", "filter_on": False,
                                                  "label": "light contact"}) + "\n")
        self.assertIn("accept", self.c.gate(Settings(move="irritated2", filter_on=False)))

    def test_original_plays_below_margin_with_acceptance(self):
        self.clearance = lambda *_: 6.0  # planned and measured below the 8 mm margin
        run = self.play(move="dying1", filter_on=False, margin_mm=8, abort_mm=5, accept_contact=True, speed=1.0)
        self.assertFalse(run.aborted, run.reason)
        self.assertIsNone(run.plan_info["plan_threshold_mm"])
        self.assertEqual(run.plan_info["entry_threshold_mm"], 5.5)  # entry: no deeper than frame 0 - 0.5 mm
        self.assertIn("original, unfiltered", self.said[0])
        self.assertTrue(run.log_path.name.endswith("_dying1_off.jsonl"))

    def test_abort_threshold_change_applies_live(self):
        self.clearance = lambda *_: 6.0
        self.seconds = 4.0
        run = self.c.start(Settings(move="yes1", filter_on=False, margin_mm=3, abort_mm=5, speed=1.0))
        self.wait_phase(run, "playing")
        self.c.set_abort(7, False)
        self.c.wait(20)
        self.assertTrue(run.aborted)
        self.assertIn("measured clearance 6.000 mm < 7 mm", run.reason)
        self.assertIn("no retreat after telemetry fault", run.recovery)
        names = [e["event"] for e in self.events(run)]
        self.assertLess(names.index("threshold_change"), names.index("abort"))
        self.assertIn("/api/move/set_target", self.posts()[-1:])  # the hold

    def test_monitor_only_does_not_abort(self):
        self.clearance = lambda *_: 6.0
        run = self.play(move="yes1", filter_on=False, margin_mm=3, abort_mm=7, monitor_only=True, speed=1.0)
        self.assertFalse(run.aborted, run.reason)
        self.assertEqual(run.summary["min_measured_mm"], 6.0)

    def test_stop_during_run_holds_without_retreat(self):
        self.seconds = 6.0
        run = self.c.start(Settings(move="yes1", speed=1.0))
        self.wait_phase(run, "playing")
        self.assertEqual(self.c.stop(), "STOP sent to the running operation (cancel + hold, no retreat)")
        self.c.wait(10)
        self.assertTrue(run.aborted)
        self.assertIn("operator stop", run.reason)
        self.assertIn("operator stop suppresses automatic retreat", run.recovery)
        self.assertIn(("WS", "/ws/sdk", {"type": "stop_move"}), self.fake.events)
        self.assertEqual(self.posts().count("/api/move/goto"), 1)  # entry only, no retreat
        self.assertLess(run.summary["ticks_sent"], run.summary["ticks_total"])
        self.assertFalse(self.c.busy)

    def test_stop_when_idle_and_one_run_at_a_time(self):
        self.assertEqual(self.c.stop(), "STOP: moves cancelled, measured hold stored")
        self.assertEqual(self.posts(), ["/api/move/set_target"])
        run = self.c.start(Settings(move="yes1", speed=1.0))
        self.assertIn("another operation", self.c.gate(Settings(move="no1")))
        with self.assertRaisesRegex(SafetyError, "another operation"):
            self.c.start(Settings(move="no1"))
        with self.assertRaisesRegex(SafetyError, "another operation"):
            self.c.return_to_neutral(Settings(move="no1"))
        self.c.wait(20)
        self.assertFalse(run.aborted, run.reason)

    def test_return_to_neutral(self):
        run = self.c.return_to_neutral(Settings(move="", geometry="pollen-coarse", margin_mm=8))
        self.c.wait(20)
        self.assertFalse(run.aborted, run.reason)
        self.assertIn("/api/move/goto", self.posts())
        self.assertAlmostEqual(self.fake.x, 0.0, places=6)

    def test_labels(self):
        run = self.play(move="yes1", filter_on=False, speed=1.0)
        row = self.c.label(run, "light contact", "brushed the left rim")
        self.assertEqual(row["move"], "yes1")
        labels = [json.loads(x) for x in self.c.labels_path.read_text().splitlines()]
        self.assertEqual(labels[0]["label"], "light contact")
        self.assertEqual(labels[0]["note"], "brushed the left rim")
        self.assertEqual(labels[0]["settings"]["filter_on"], False)
        self.assertEqual(self.events(run)[-1]["event"], "label")
        self.assertIn("yes1", self.c.known_hits())
        with self.assertRaises(ValueError):
            self.c.label(run, "maybe")
        with self.assertRaises(ValueError):
            self.c.label(LiveRun("neutral", Settings(move="x"), run.log_path, done=True), "no contact")

    def test_announcement(self):
        self.assertEqual(announcement(Settings(move="dying1", margin_mm=8, speed=0.5)),
                         "dying, filtered, 8 millimetres, half speed, abort at 5")
        self.assertEqual(announcement(Settings(move="side_peekaboo", filter_on=False, monitor_only=True, speed=0.25)),
                         "side peekaboo, original, unfiltered, quarter speed, monitor only")


class RecoveryTests(LiveBase):
    """Recovery from a pose in contact: the fake head rests at x = 3 mm, which reads 0.2 mm here."""

    def setUp(self):
        super().setUp()
        self.base, self.offset = 0.2, 0.0
        # Clearance grows as the head moves towards x = 0 (neutral) or along -x (the contact normal).
        self.clearance = lambda pose, by: self.base + self.offset + (0.003 - pose[0, 3]) * 1000
        self.c.contact_factory = lambda g: (lambda pose, by: (self.clearance(pose, by), self.normal))
        self.normal = np.array([-1.0, 0.0, 0.0])

    def wait_goto(self, timeout=10):
        until = time.monotonic() + timeout
        while self.fake.active_goto is None:
            self.assertLess(time.monotonic(), until)
            time.sleep(0.005)

    def test_neutral_from_contact_below_abort_threshold(self):
        run = self.c.return_to_neutral(Settings(move="", margin_mm=8, abort_mm=5))
        self.c.wait(20)
        self.assertFalse(run.aborted, run.reason)
        self.assertAlmostEqual(self.fake.x, 0.0, places=6)
        guard = next(e for e in self.events(run) if e["event"] == "recovery_guard")
        self.assertAlmostEqual(guard["start_mm"], 0.2, places=6)
        self.assertAlmostEqual(guard["measured_abort_mm"], -0.8, places=6)

    def test_neutral_aborts_on_drop_below_start(self):
        run = self.c.return_to_neutral(Settings(move="", margin_mm=8, abort_mm=5))
        self.wait_goto()
        self.offset = -2.0  # the measured pose now reads 1.8 mm deeper than the start
        self.c.wait(20)
        self.assertTrue(run.aborted)
        self.assertIn("measured clearance", run.reason)
        self.assertIn("< -0.8 mm", run.reason)
        self.assertNotIn("ExceptionGroup", run.reason)
        self.assertIn("hold stored", run.recovery)

    def test_back_off_along_normal(self):
        run = self.c.back_off(Settings(move="", abort_mm=5), 2.0)
        self.c.wait(20)
        self.assertFalse(run.aborted, run.reason)
        self.assertAlmostEqual(self.fake.x, 0.001, places=6)
        plan = next(e for e in self.events(run) if e["event"] == "back_off_plan")
        self.assertAlmostEqual(plan["end_mm"], 2.2, places=6)
        self.assertTrue(run.log_path.name.endswith("_back_off.jsonl"))

    def test_back_off_refuses_a_deeper_target(self):
        self.normal = np.array([1.0, 0.0, 0.0])
        run = self.c.back_off(Settings(move=""), 2.0)
        self.c.wait(20)
        self.assertTrue(run.aborted)
        self.assertIn("does not clear the shell", run.reason)
        self.assertNotIn("/api/move/goto", self.posts())

    def test_abort_hold_in_contact_offers_back_off(self):
        self.base, self.seconds = 6.0, 4.0
        run = self.c.start(Settings(move="yes1", filter_on=False, margin_mm=3, abort_mm=4, speed=1.0))
        self.wait_phase(run, "playing")
        self.offset = -2.5
        self.c.wait(20)
        self.assertTrue(run.aborted)
        self.assertTrue(run.back_off_offered)
        self.assertLess(run.held_mm, 4)
        names = [e["event"] for e in self.events(run)]
        self.assertLess(names.index("hold"), names.index("back_off_offered"))

    def test_play_from_contact_explains_instead_of_taskgroup(self):
        run = self.play(move="yes1", filter_on=False, margin_mm=0, abort_mm=5, speed=1.0)
        self.assertTrue(run.aborted)
        self.assertIn("measured clearance 0.200 mm < 5 mm", run.reason)
        self.assertIn("Back off", run.reason)
        self.assertNotIn("TaskGroup", run.reason)
        self.assertEqual(self.posts(), [])

    def test_describe_unwraps_groups(self):
        try:
            raise ExceptionGroup("unhandled errors in a TaskGroup", [
                SafetyError("telemetry fault: measured clearance 0.2 mm < 5 mm"),
                ExceptionGroup("inner", [ValueError("x")])])
        except ExceptionGroup as e:
            self.assertEqual(describe(e), "SafetyError: telemetry fault: measured clearance 0.2 mm < 5 mm"
                                          " | ValueError: x")


class PoseFake(FakeDaemon):
    """Goto moves the whole head pose (min-jerk, slerp); set_target stores without moving."""

    def __init__(self):
        super().__init__()
        self.goto_durations = []

    def state(self):
        self.update_goto()
        st = super().state()
        st["head_pose"]["m"] = self.head.ravel().tolist()
        return st

    def update_goto(self):
        if self.active_goto is None:
            return
        from scipy.spatial.transform import Slerp

        uid, start, duration, a, b = self.active_goto
        t = min(1.0, (time.monotonic() - start) / duration)
        u = 10 * t**3 - 15 * t**4 + 6 * t**5
        rot = Slerp([0, 1], Rotation.from_matrix([a[:3, :3], b[:3, :3]]))(u).as_matrix()
        self.head = np.eye(4)
        self.head[:3, :3], self.head[:3, 3] = rot, (1 - u) * a[:3, 3] + u * b[:3, 3]
        self.x = self.head[0, 3]
        if t == 1:
            self.moves.remove(uid)
            self.active_goto = None

    slow_first = 0.0

    async def dispatch(self, request):
        # A new connection to the robot costs ~100 ms: delay the first status GET, then the telemetry handshake.
        if self.slow_first and request.path in ("/api/daemon/status", "/api/state/ws/full"):
            delay = self.slow_first
            self.slow_first = 0.15 if request.path == "/api/daemon/status" else 0.0
            await asyncio.sleep(delay)
        if request.path != "/api/move/goto":
            return await super().dispatch(request)
        from uuid import uuid4
        from aiohttp import web

        data = await request.json()
        self.events.append((request.method, request.path, data))
        self.goto_durations.append(data["duration"])
        uid = str(uuid4())
        self.moves.append(uid)
        self.active_goto = (uid, time.monotonic(), data["duration"], self.head.copy(),
                            np.array(data["head_pose"]["m"]).reshape(4, 4))
        return web.json_response({"uuid": uid})


class SimplePageTests(LiveBase):
    def setUp(self):
        super().setUp()
        asyncio.run_coroutine_threadsafe(self.fake.__aexit__(), self.c.loop).result(5)
        self.fake = PoseFake()
        asyncio.run_coroutine_threadsafe(self.fake.__aenter__(), self.c.loop).result(5)
        self.c.url = self.fake.url

    def simple(self, move, mode):
        run = self.c.simple_start(move, mode)
        self.c.wait(40)
        return run

    def logs(self):
        return sorted((self.tmp / "logs").glob("*.jsonl"))

    def test_original_then_filtered(self):
        self.c.precompute(["dying1"]).join()
        self.simple("dying1", "both")  # a known hit: no acceptance gate on the simple page
        names = [p.name.split("_", 1)[1] for p in self.logs()]
        self.assertEqual(names, ["dying1_off.jsonl", "dying1_v2.jsonl"])  # "filtered" is filter v2
        off, on = ([json.loads(x) for x in p.read_text().splitlines()] for p in self.logs())
        self.assertTrue(on[0]["v2"] and on[0]["filter_on"])
        self.assertTrue(next(e for e in on if e["event"] == "plan")["backend"].startswith("filter v2"))
        self.assertEqual(off[0]["page"], "simple")
        self.assertEqual((off[0]["speed"], off[0]["margin_mm"], off[0]["monitor_only"]), (1.0, 8.0, True))
        self.assertTrue(any(e["event"] == "state" for e in off) and any(e["event"] == "state" for e in on))
        self.assertTrue(all(e["completed"] for e in (off[-1], on[-1])), (off[-1]["reason"], on[-1]["reason"]))
        # entry, neutral, entry, neutral: short checked gotos; the head always ends at neutral
        self.assertEqual(len(self.fake.goto_durations), 4)
        self.assertEqual(self.fake.goto_durations[0], 1.0)
        self.assertEqual(self.fake.goto_durations[1], 1.5)
        np.testing.assert_allclose(self.fake.head, np.eye(4), atol=1e-9)
        self.assertIn("at_neutral", [e["event"] for e in on])
        line = self.c.simple_result
        self.assertRegex(line, r"^Original: min clearance [\d.]+ mm, 0 % .* · Predictive clearance: min clearance [\d.]+ mm, "
                               r"\d+ % of ticks modified by the filter$")
        # one connection check per sequence, no other preflight GET
        gets = [p for m, p, _ in self.fake.events if m == "GET" and not p.startswith("/api/state")]
        self.assertEqual(gets.count("/api/daemon/status"), 1)
        self.assertNotIn("/api/apps/current-app-status", gets)

    def test_original_then_filtered_v1(self):
        self.simple("dying1", "both_v1")
        names = [p.name.split("_", 1)[1] for p in self.logs()]
        self.assertEqual(names, ["dying1_off.jsonl", "dying1_on.jsonl"])  # the per-tick filter, as before
        on = [json.loads(x) for x in self.logs()[1].read_text().splitlines()]
        self.assertFalse(on[0]["v2"])
        self.assertEqual((on[0]["geometry"], on[0]["margin_mm"]), ("pollen-coarse", 8.0))
        self.assertRegex(self.c.simple_result, r"· Target clearance: min clearance")

    def test_precompute_includes_v2(self):
        self.c.precompute(["yes1"]).join()
        keys = set(self.c._plans)
        self.assertIn(("yes1", True, False, True, "pollen-coarse", 8.0, 1.0), keys)  # v2
        self.assertIn(("yes1", True, False, False, "pollen-coarse", 8.0, 1.0), keys)  # v1
        self.assertIn(("yes1", False, False, False, "pollen-coarse", 8.0, 1.0), keys)  # original

    def write_optimized(self, name="dying1", dx=0.0005):
        """A synthetic <move>.optimized.json: the synthetic sweep shifted along x (modified on every frame)."""
        from demo.trajectory import SCHEMA

        tr = synthetic(name, self.seconds)
        frames = []
        for k, t in enumerate(tr.t):
            head = tr.head[k].copy()
            head[0, 3] += dx
            frames.append({"t": round(float(t), 4), "head": head.tolist(), "body_yaw": 0.0, "antennas": [0.0, 0.0],
                           "clearance_mm": 10.0, "modified": True})
        doc = {"schema": SCHEMA, "move": name, "source": "emotions", "kind": "filtered", "known_hit": True,
               "filter": {"margin_mm": 3.0, "geometry": "rim60", "geometry_hash": "test", "git": "test",
                          "method": "test optimiser"}, "rate_hz": 50, "frames": frames}
        (self.tmp / f"{name}.optimized.json").write_text(json.dumps(doc))

    def test_original_then_optimized(self):
        self.write_optimized()
        self.assertTrue(self.c.has_optimized("dying1"))
        self.assertFalse(self.c.has_optimized("yes1"))
        self.c.precompute(["dying1"]).join()
        self.simple("dying1", "both_optimized")
        names = [p.name.split("_", 1)[1] for p in self.logs()]
        self.assertEqual(names, ["dying1_off.jsonl", "dying1_opt.jsonl"])
        off, opt = ([json.loads(x) for x in p.read_text().splitlines()] for p in self.logs())
        self.assertTrue(opt[0]["optimized"] and opt[0]["filter_on"])
        self.assertTrue(all(e["completed"] for e in (off[-1], opt[-1])), (off[-1]["reason"], opt[-1]["reason"]))
        plan = next(e for e in opt if e["event"] == "plan")
        self.assertEqual(plan["backend"], "offline optimiser")
        sent = [e["requested"]["head"][0][3] for e in opt if e["event"] == "tick"]
        self.assertAlmostEqual(sent[0], 0.0035)  # the optimized frames were streamed, not the original
        self.assertEqual(len(self.fake.goto_durations), 4)
        np.testing.assert_allclose(self.fake.head, np.eye(4), atol=1e-9)
        self.assertRegex(self.c.simple_result, r"^Original: .* · Whole-move optimisation: min clearance [\d.]+ mm, 100 % of ticks "
                                               r"modified by the offline optimiser$")

    def test_optimized_alone_and_refusals(self):
        with self.assertRaisesRegex(SafetyError, "no optimized trajectory for dying1"):
            self.c.simple_start("dying1", "optimized")
        self.write_optimized()
        self.simple("dying1", "optimized")
        self.assertRegex(self.c.simple_result, r"^Whole-move optimisation: min clearance")
        self.assertNotIn("stopped", self.c.simple_result)
        # Faster than 1.25x the original (a jump on one frame): the plan check refuses it before any motion.
        doc = json.loads((self.tmp / "dying1.optimized.json").read_text())
        doc["frames"][10]["head"][0][3] += 0.01
        (self.tmp / "dying1.optimized.json").write_text(json.dumps(doc))
        self.c._plans.clear()
        n_posts = len(self.posts())
        self.simple("dying1", "optimized")
        self.assertIn("plan refused", self.c.simple_result)
        self.assertEqual(len(self.posts()), n_posts)

    def test_measured_abort_is_off(self):
        self.clearance = lambda *_: 1.0  # far below the 5 mm abort and 8 mm margin, measured and planned
        self.simple("yes1", "original")
        self.assertIn("Original: min clearance 1.0 mm", self.c.simple_result)
        self.assertNotIn("stopped", self.c.simple_result)

    def test_filtered_refused_by_plan_check(self):
        # The (synthetic, unfiltered by this fake geometry) plan dips below the margin mid-move: refused.
        self.clearance = lambda pose, by: 20.0 if pose[0, 3] <= 0.0035 else 1.0
        for mode in ("filtered", "filtered_v1"):
            self.simple("yes1", mode)
            self.assertIn("plan refused", self.c.simple_result)
        self.assertEqual([m for m, *_ in self.fake.events if m == "POST"], [])

    def test_stop_holds(self):
        self.seconds = 6.0
        run = self.c.simple_start("yes1", "both")
        self.wait_phase(run, "playing")
        self.c.stop()
        self.c.wait(10)
        self.assertIn("stopped: SafetyError: operator stop", self.c.simple_result)
        self.assertNotIn("Predictive clearance:", self.c.simple_result)  # the second part never starts
        self.assertIn(("WS", "/ws/sdk", {"type": "stop_move"}), self.fake.events)
        self.assertEqual(len(self.fake.goto_durations), 2)  # entry, then neutral after the settled hold
        self.assertIn("back at neutral", self.c.last_play.recovery)
        np.testing.assert_allclose(self.fake.head, np.eye(4), atol=1e-9)

    def test_start_in_contact_backs_off_then_plays_and_returns(self):
        # Contact at the resting pose: -0.5 mm, rising 1 mm per mm along +y (the contact normal).
        self.clearance = lambda pose, by: -0.5 + 1000 * pose[1, 3]
        self.c.contact_factory = lambda g: (lambda pose, by: (self.clearance(pose, by), np.array([0.0, 1.0, 0.0])))
        self.simple("dying1", "original")
        ev = [json.loads(x) for x in self.logs()[-1].read_text().splitlines()]
        names = [e["event"] for e in ev]
        self.assertTrue(ev[-1]["completed"], ev[-1]["reason"])
        self.assertLess(names.index("back_off_plan"), names.index("tick"))
        self.assertEqual(names.count("backed_off"), 2)  # before the entry and before the return to neutral
        np.testing.assert_allclose(self.fake.head, np.eye(4), atol=1e-9)

    def test_useless_back_off_is_skipped_and_the_checked_path_still_used(self):
        self.clearance = lambda pose, by: -0.5 + 1000 * pose[1, 3]
        self.c.contact_factory = lambda g: (lambda pose, by: (self.clearance(pose, by), np.array([0.0, -1.0, 0.0])))
        self.simple("yes1", "original")
        names = [json.loads(x)["event"] for x in self.logs()[-1].read_text().splitlines()]
        self.assertNotIn("stopped", self.c.simple_result)
        self.assertIn("back_off_skipped", names)
        self.assertNotIn("backed_off", names)
        np.testing.assert_allclose(self.fake.head, np.eye(4), atol=1e-9)

    def test_entry_near_the_shell_is_not_blocked_by_the_margin(self):
        self.clearance = lambda *_: 3.0  # below the 8 mm margin everywhere, but not decreasing
        self.simple("yes1", "original")
        self.assertNotIn("stopped", self.c.simple_result)
        self.assertEqual(len(self.fake.goto_durations), 2)

    def test_slow_first_request_and_telemetry_handshake(self):
        self.fake.slow_first = 0.2  # > the strict 50-250 ms timeouts, < the page's 300 ms
        self.simple("yes1", "original")
        self.assertNotIn("stopped", self.c.simple_result)
        self.assertEqual(len(self.fake.goto_durations), 2)

    def test_timeout_message_names_the_request(self):
        self.fake.slow_first = 0.5
        self.simple("yes1", "original")
        self.assertIn("GET /api/daemon/status: no reply within 300 ms", self.c.simple_result)

    def test_page_builds(self):
        from demo.live_ui import build_simple, simple_status

        self.assertTrue(simple_status(self.c).startswith("Ready"))
        self.use_test_sweep()
        page = build_simple(self.c, ["sweep_test"])
        labels = {item["props"]["value"] for item in page.config["components"] if item["type"] == "button"}
        self.assertTrue({"Original", "Target clearance", "Predictive clearance", "Whole-move optimisation",
                         "Original → Target clearance", "Original → Predictive clearance",
                         "Original → Whole-move optimisation", "Sweep: Target clearance",
                         "Sweep: Predictive clearance"}.issubset(labels))

    def use_test_sweep(self, seconds=1.0):
        """A two-segment limit sweep built on the synthetic x move (the real ones last 11-25 s)."""
        from demo.sweeps import Segment, Sweep

        move = synthetic("sweep_test", seconds)
        half = seconds / 2
        sweep = Sweep("sweep_test", "Test sweep", move, (Segment("test: first half", 0.0, half),
                                                         Segment("test: second half", half, seconds)))
        self.c.sweep_source = lambda name: sweep if name == "sweep_test" else None
        return sweep

    def tolerate_stalls(self):
        """A busy CI machine can stall this process for longer than the 100 ms telemetry watchdog, which then aborts
        the run, as it should on the robot. For tests about something else; test_safety covers the watchdog."""
        for name, value in (("robot.safety.monitor.STALE_S", 10.0), ("robot.safety.monitor.MIN_TELEMETRY_HZ", 0),
                            ("demo.live_core.SIMPLE_NET_TIMEOUT_S", 10.0),
                            ("demo.live_core.SIMPLE_FIRST_SAMPLE_S", 10.0)):
            p = patch(name, value)
            p.start()
            self.addCleanup(p.stop)

    def test_limit_sweep_v2_at_half_speed(self):
        from demo.live_ui import simple_status

        self.tolerate_stalls()
        self.use_test_sweep()
        self.c.precompute(["yes1"], sweeps=["sweep_test"]).join()
        keys = set(self.c._plans)
        for v2 in (True, False):
            for speed in (1.0, 0.5):
                self.assertIn(("sweep_test", True, False, v2, "pollen-coarse", 8.0, speed), keys)
        self.assertNotIn(("sweep_test", False, False, False, "pollen-coarse", 8.0, 1.0), keys)  # no original
        lines, write_log = [], self.c._log

        def log(event, **details):  # read the status line as each segment starts, not by polling
            write_log(event, **details)
            if event == "segment":
                lines.append(simple_status(self.c))

        self.c._log = log
        run = self.c.simple_start("sweep_test", "filtered", 0.5)
        self.c.wait(40)
        self.assertFalse(run.aborted, run.reason)
        self.assertEqual(len(lines), 2, lines)
        self.assertIn("test: first half", lines[0])
        self.assertIn("test: second half", lines[1])
        self.assertEqual([p.name.split("_", 1)[1] for p in self.logs()], ["sweep_test_v2.jsonl"])
        ev = [json.loads(x) for x in self.logs()[0].read_text().splitlines()]
        self.assertEqual((ev[0]["speed"], ev[0]["v2"]), (0.5, True))
        self.assertTrue(ev[-1]["completed"], ev[-1]["reason"])
        self.assertEqual([e["label"] for e in ev if e["event"] == "segment"], ["test: first half", "test: second half"])
        rows = [e for e in ev if e["event"] == "sweep_segment"]
        self.assertEqual([r["segment"] for r in rows], ["test: first half", "test: second half"])
        for r in rows:
            for kind in ("planned", "predicted", "measured"):
                self.assertIsNotNone(r[kind]["head_mm"], (kind, r))
                self.assertIn(r[kind]["head_region"], ("front", "front-left", "left", "back-left", "back",
                                                       "back-right", "right", "front-right"))
                self.assertIn(r[kind]["rod"], range(1, 7))
            self.assertGreater(r["measured"]["samples"], 0)
        # streamed at half speed: twice the ticks of the 1 s move; a late player skips ticks and logs how many
        ticks = [e for e in ev if e["event"] == "tick"]
        self.assertEqual(sum(1 + e["skipped"] for e in ticks), 101)
        self.assertEqual(ticks[-1]["tick"], 100)
        np.testing.assert_allclose([e["trajectory_s"] for e in ticks], [e["tick"] * 0.01 for e in ticks], atol=1e-9)
        np.testing.assert_allclose(self.fake.head, np.eye(4), atol=1e-9)  # back to idle
        res = self.c.simple_result
        self.assertRegex(res, r"^Predictive clearance at 0\.5×: min clearance [\d.]+ mm")
        self.assertIn("| segment | head predicted | head measured | rod predicted | rod measured |", res)
        self.assertRegex(res, r"\| test: first half \| [\d.]+ mm [a-z-]+ \| [\d.]+ mm [a-z-]+ \| rod \d [\d.]+ mm \| "
                              r"rod \d [\d.]+ mm \|")

    def test_limit_sweep_v1_and_refusals(self):
        self.use_test_sweep()
        for mode in ("original", "both", "both_v1", "optimized"):
            with self.assertRaises(SafetyError):
                self.c.simple_start("sweep_test", mode)
        with self.assertRaisesRegex(ValueError, "limit sweep speed"):
            self.c.simple_start("sweep_test", "filtered", 0.25)
        with self.assertRaisesRegex(ValueError, "0.5x is for limit sweeps"):
            self.c.simple_start("yes1", "filtered", 0.5)
        self.assertEqual(self.fake.events, [])
        self.simple("sweep_test", "filtered_v1")
        self.assertRegex(self.c.simple_result, r"^Target clearance: min clearance .*\n\n\*\*Test sweep\*\*")
        self.assertEqual([p.name.split("_", 1)[1] for p in self.logs()], ["sweep_test_on.jsonl"])


class LiveUITests(unittest.TestCase):
    def test_build_and_plot(self):
        from demo.live_ui import build, plot_frame

        c = Controller("http://127.0.0.1:9", log_dir=tempfile.mkdtemp(), labels_path=Path(tempfile.mkdtemp()) / "l.jsonl")
        self.addCleanup(c.close)
        verdicts = {g: {} for g in ("pollen-coarse", "rim60")}
        self.assertIsNotNone(build(c, verdicts))
        run = LiveRun("play", Settings(move="yes1"), Path("x.jsonl"), planned=([0, 1], [10, 12]),
                      measured_t=[5.0, 5.5], measured_mm=[11, 9], stream_start=5.0)
        df = plot_frame(run)
        self.assertEqual(set(df["series"]), {"planned (sent)", "measured", "margin", "abort"})


if __name__ == "__main__":
    unittest.main()
