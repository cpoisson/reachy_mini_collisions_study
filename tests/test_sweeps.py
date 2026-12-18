"""Limit sweeps (demo/sweeps.py): offline only, nothing is sent to a robot."""

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from demo import sweeps
from demo.trajectory import load
from reachy_collision.frames import world_to_body


class SweepTests(unittest.TestCase):
    def test_durations_speeds_and_segments(self):
        for name in sweeps.NAMES:
            with self.subTest(name=name):
                s = sweeps.build(name)
                duration = s.move.t[-1]
                self.assertTrue(10 <= duration <= 25, duration)
                np.testing.assert_allclose(np.diff(s.move.t), 0.02)
                lin, rot, yaw = sweeps.peak_speeds(s.move)
                # the library goes up to about 1.6 m/s and 2000 deg/s: these stay slow
                self.assertLess(lin, 50)
                self.assertLess(rot, 60)
                self.assertLess(yaw, 50)
                self.assertEqual(s.segments[0].t0, 0.0)
                self.assertAlmostEqual(s.segments[-1].t1, duration)
                for a, b in zip(s.segments, s.segments[1:]):
                    self.assertAlmostEqual(a.t1, b.t0)
                    self.assertLess(a.t0, a.t1)
                # starts and ends at the idle pose
                for k in (0, -1):
                    np.testing.assert_allclose(s.move.head[k], np.eye(4), atol=1e-9)
                    self.assertAlmostEqual(s.move.body_yaw[k], 0.0)

    def test_tilt_circle_labels(self):
        s = sweeps.build("sweep_tilt_circle")
        labels = [g.label for g in s.segments]
        self.assertIn("tilt circle z=0: lean back", labels)
        self.assertIn("tilt circle z=-15: lean forward-right", labels)
        i = labels.index("tilt circle z=0: lean back")
        k = int(round((s.segments[i].t0 + s.segments[i].t1) / 2 / 0.02))
        top = s.move.head[k][:3, 2]  # head z axis leans back (-x)
        self.assertLess(top[0], -0.5)
        self.assertAlmostEqual(abs(top[1]), 0.0, places=1)

    def test_requests_reach_beyond_the_boundary(self):
        from reachy_collision.filter_v2 import FilterV2

        f = FilterV2()
        for name in sweeps.NAMES:
            with self.subTest(name=name):
                m = sweeps.build(name).move
                head, rod = np.inf, np.inf
                for H, by in zip(m.head[::5], m.body_yaw[::5]):
                    T = world_to_body(H, by)
                    if f.ik6(T) is None:
                        continue
                    head = min(head, f.head.contact(T)[0])
                    rod = min(rod, float(np.min(f.rod_centres(T))))
                # into the shell (rim60), or a rod centre-line within the 2.5 mm shaft radius of the rim band
                self.assertTrue(head < 0 or rod < 2.5, (head, rod))

    def test_export_schema_refused_by_the_player(self):
        s = sweeps.build("sweep_body_yaw")
        doc = sweeps.document(s)
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "sweep_body_yaw.requested.json"
            path.write_text(json.dumps(doc))
            with self.assertRaisesRegex(ValueError, "refusing a requested/unfiltered trajectory for a known hit"):
                load(path)
            doc["known_hit"] = False  # the schema itself is valid
            path.write_text(json.dumps(doc))
            traj = load(path)
        self.assertEqual(len(traj.targets), len(s.move.t))
        np.testing.assert_allclose(traj.targets[300].head, s.move.head[300], atol=2e-6)

    def test_committed_files_match_the_generator(self):
        for name in sweeps.NAMES:
            with self.subTest(name=name):
                path = sweeps.OUT_DIR / f"{name}.requested.json"
                self.assertEqual(json.loads(path.read_text()), json.loads(json.dumps(sweeps.document(sweeps.build(name)))))

    def test_body_yaw_sweep_plans_through_filter_v2_and_v1(self):
        from demo.live_core import SIMPLE, Settings, default_clearance, prepare

        s = sweeps.build("sweep_body_yaw")
        clearance = default_clearance("pollen-coarse")
        v2 = prepare(Settings(s.name, True, v2=True, **SIMPLE), s.move, clearance)
        self.assertGreater(v2.modified, 0)
        v1 = prepare(Settings(s.name, True, **SIMPLE), s.move, clearance)
        self.assertGreaterEqual(min(v1.planned_mm), 8.0 - 0.1)
        from reachy_collision.filter_v2 import FilterV2

        rows = sweeps.plan_report(s, v2.traj, FilterV2())
        self.assertEqual(len(rows), len(s.segments))
        for r in rows:
            # rides the margin, not the shell: a slow sweep may come to the region's static term + 0.3 mm (#42)
            self.assertGreater(r["predicted"]["head_mm"], 0.3)


if __name__ == "__main__":
    unittest.main()
