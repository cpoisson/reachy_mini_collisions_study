"""Live UI logic against the loopback fake daemon of test_safety (no robot, no network beyond loopback)."""

import asyncio
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_safety import FakeDaemon  # noqa: E402

from demo.live_core import Controller, LiveRun, Settings, announcement, describe  # noqa: E402
from reachy_collision.moves import Trajectory  # noqa: E402
from safety import SafetyError  # noqa: E402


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
                            announce=self.said.append)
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
