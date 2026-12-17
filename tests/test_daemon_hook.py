"""The daemon pose-filter adapter (reachy_collision.daemon_hook), without a daemon."""

import numpy as np
import pytest

pytest.importorskip("reachy_collision_native")

from reachy_collision.daemon_hook import DaemonPoseFilter, make_filter  # noqa: E402
from reachy_collision.frames import pose_from_xyzrpy  # noqa: E402


def _sweep(n=60):
    """Neutral, then the head lowered and rolled into the rim (the request penetrates)."""
    for k in range(n):
        a = min(1.0, k / 30)
        yield pose_from_xyzrpy(0.0, 0.0, -0.02 * a, np.radians(35) * a, np.radians(8) * a, 0.0)


def _run(f, t0=100.0):
    out = []
    for k, p in enumerate(_sweep()):
        q, by = f(p, 0.0, t0 + 0.02 * k)
        out.append((q, by))
    return out


def test_enforce_keeps_margin():
    f = DaemonPoseFilter(mode="enforce", summary_s=0)
    out = _run(f)
    ticks = list(f.ticks)
    assert min(k.request_clearance_mm for k in ticks) < 0  # the request does penetrate
    assert min(k.clearance_mm for k in ticks) >= f.margin_mm - 0.1
    assert any(k.modified for k in ticks)
    # the returned pose is the one the filter checked
    assert np.allclose(out[-1][0], ticks[-1].pose_out)


def test_log_mode_observes():
    f = make_filter("log")
    _run(f)
    assert f.calls == 60 and f.reseeds == 1
    assert min(k.request_clearance_mm for k in f.ticks) < 0


def test_gap_reseeds():
    f = DaemonPoseFilter(mode="enforce", summary_s=0)
    p = pose_from_xyzrpy(0, 0, 0, 0, 0, 0)
    f(p, 0.0, 1.0)
    f(p, 0.0, 1.02)
    f(p, 0.0, 2.0)  # IK not run for ~1 s (joint-space command): stale state
    assert f.reseeds == 2


def test_rejects_unknown_profile_and_mode():
    with pytest.raises(ValueError):
        DaemonPoseFilter(mode="enforce", profile="no-such-profile")
    with pytest.raises(ValueError):
        DaemonPoseFilter(mode="off")
