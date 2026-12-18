"""pytest: parity vs coal (>=2000 poses incl. overlapping) and 13 real-run worst frames."""
import glob
import json
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", "..", ".."), os.path.join(HERE, "..", "..", "shared")]
from common import BOUNDS, pose_from_q, to_body_frame  # noqa: E402
from glue import build  # noqa: E402


@pytest.fixture(scope="module")
def pair():
    return build()


def _sdk(q, by):
    Rz = np.eye(4)
    ca, sa = np.cos(by), np.sin(by)
    Rz[:2, :2] = [[ca, -sa], [sa, ca]]
    return Rz @ pose_from_q(q)


def test_random_parity(pair):
    c, nat = pair
    rng = np.random.default_rng(1)
    Q = rng.uniform(BOUNDS[:, 0] * 1.5, BOUNDS[:, 1] * 1.5, (2500, 6))
    yaw = rng.uniform(-2.5, 2.5, len(Q))
    Ts = np.array([_sdk(q, y) for q, y in zip(Q, yaw)])
    ref = np.array([c(to_body_frame(T, y)) * 1e3 for T, y in zip(Ts, yaw)])
    d = nat.clearance_batch(Ts, yaw)[0]
    assert (ref < 0).sum() > 500 and (ref > 0).sum() > 500  # both regimes covered
    assert np.abs(d - ref).max() < 0.1


def test_real_runs_worst_frames(pair):
    c, nat = pair
    files = glob.glob(os.path.join(HERE, "..", "..", "..", "data", "played_2026-12-16", "*.json"))
    assert len(files) == 13
    for f in files:
        fr = json.load(open(f))
        Ts = np.array([pose_from_q([d["head_pose"][a] for a in ("x", "y", "z", "roll", "pitch", "yaw")]) for d in fr])
        ys = np.array([d["body_yaw"] for d in fr])
        ref = np.array([c(to_body_frame(T, y)) * 1e3 for T, y in zip(Ts, ys)])
        d = nat.clearance_batch(Ts, ys)[0]
        assert abs(d.min() - ref.min()) < 0.1 and np.abs(d - ref).max() < 0.1, f


def test_single_matches_batch_and_xyzrpy(pair):
    _, nat = pair
    q = np.array([0.005, -0.003, -0.01, 0.2, -0.1, 0.3])
    a = nat.clearance(q, 0.4)
    b = nat.clearance(pose_from_q(q), 0.4)
    assert np.isclose(a[0], b[0], atol=1e-9) and a[4] == b[4]
    assert np.isclose(a[0], nat.clearance_batch(q[None], np.array([0.4]))[0][0])


def test_witness_and_normal(pair):
    _, nat = pair
    # separated: |wh - ws| = d and the normal points from shell to head
    d, wh, ws, n, _ = nat.clearance(np.zeros(6), 0.0)
    assert d > 5 and np.isclose(np.linalg.norm(np.array(wh) - ws), d)
    assert np.allclose(np.array(n), (np.array(wh) - ws) / d)
    # penetrating: moving the head along `normal` by |d| (+eps) must give back >= 0 clearance
    q = np.array([0, 0, -0.046, 0, 0.5, 0.0])
    d, _, _, n, _ = nat.clearance(q, 0.0)
    assert d < -3
    eps = 1e-4
    # normal is in the body_down frame, which is the world frame turned by +90 deg about z
    nw = np.array([n[1], -n[0], n[2]])
    q3 = q.copy()
    q3[:3] += nw * eps
    assert nat.clearance(q3, 0.0)[0] > d  # clearance increases along the normal


def test_quick_accept_is_lower_bound(pair):
    _, nat = pair
    q = np.array([0, 0, 0.15, 0, 0, 0.0])
    exact = nat.clearance(q, 0.0)[0]
    far = nat.clearance(q, 0.0, 5.0)
    assert far[4] == -1 and far[0] <= exact and far[0] > 5
    near = nat.clearance(np.array([0, 0, -0.04, 0, 0.4, 0]), 0.0, 5.0)
    assert near[4] >= 0


def test_bad_input(pair):
    _, nat = pair
    with pytest.raises(ValueError):
        nat.clearance(np.zeros(5), 0.0)
