"""Native filter v2: full-mode parity with the Python filter v2, the causal mode's invariants (slack, speed,
rod rule), deadline and budget fail-safes, and the shared parameter file. Needs the emotions dataset in the HF
cache (HF_HUB_OFFLINE=1)."""
import json
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, ".."), os.path.join(HERE, "..", "..")]
from glue import build_v2  # noqa: E402
from reachy_collision.filter_v2 import FilterV2, V2Config, filter_move, predict_move  # noqa: E402
from reachy_collision.frames import pose_delta, world_to_body  # noqa: E402
from reachy_collision.moves import load_move  # noqa: E402

TOL_MM, TOL_DEG = 0.1, 0.1
PARITY = ["fear1", "helpful1", "side_to_side_sway", "waiting", "lonely1"]


def _rate(m):
    return 1.0 / float(np.median(np.diff(m.t)))


def _causal(name, **kw):
    m = load_move(name)
    cfg = V2Config(rate_hz=_rate(m))
    f = build_v2(cfg, causal=True, **kw)
    out = []
    for k in range(len(m.t)):
        f.step(np.asarray(m.head[k], float), float(m.body_yaw[k]), float(m.t[k]), m.name)
        out.append(f.last)
    return m, cfg, f, out


@pytest.mark.parametrize("name", PARITY)
def test_full_mode_matches_python(name):
    m = load_move(name)
    _, py = filter_move(m)
    nf = build_v2(V2Config(rate_hz=_rate(m)))
    r = nf.run(np.asarray(m.head, float), [float(x) for x in m.body_yaw], m.name)
    for k, a in enumerate(py):
        dl, da = pose_delta(a.pose, r["pose"][k])
        assert a.cls == r["cls"][k], (k, a.cls, r["cls"][k])
        assert dl * 1e3 < TOL_MM and math.degrees(da) < TOL_DEG, (k, dl * 1e3, math.degrees(da))
        assert a.body_yaw == pytest.approx(r["body_yaw"][k], abs=1e-9)


def test_prediction_and_rod_rule_match_python_per_rod():
    """predict_move (lag model, FK, regional head slack, per-rod rule with different parameters per rod)."""
    cfg = V2Config(rod_tau_s=(0.15, 0.1, 0.2, 0.25, 0.12, 0.15), rod_margin_mm=(0.3, 0.3, 0.5, 0.5, 0.8, 0.3),
                   rod_cap_mm=(8, 8, 9, 9, 10, 8), rod_vcap_mm_s=(20, 20, 15, 15, 10, 20))
    m = load_move("dance2")
    f = FilterV2(cfg)
    body = [world_to_body(np.asarray(h, float), float(b)) for h, b in zip(m.head, m.body_yaw)][:400]
    py = predict_move(f, body)
    nat = build_v2(cfg).predict_move(np.asarray(body))
    # head: GJK tolerance (different hull warm-start histories); rods: FK round-off (PyPI vs git build of the kinematics crate)
    np.testing.assert_allclose(nat["head_slack"], py["head_slack"], atol=1e-2, equal_nan=True)
    for key in ("rod_slack", "rod_gate"):
        np.testing.assert_allclose(nat[key], py[key], atol=1e-3, equal_nan=True)
    np.testing.assert_allclose(nat["rod_v"], py["rod_v"], atol=1e-2)
    assert np.nanmin(py["rod_gate"]) < 0  # the request does break the rule: the test is not vacuous


@pytest.mark.parametrize("name", ["fear1", "dying1", "side_to_side_sway", "dance2"])
def test_causal_slack_invariant_and_rod_rule(name):
    """Every accepted causal output keeps the gate (target, predicted head, predicted rods): slack >= 0, or
    from inside the margin no decrease; the rod part is the approach-speed rule on the rod-model prediction."""
    _, _, f, out = _causal(name)
    prev = None
    for k, t in enumerate(out):
        assert not ({"error", "deadline", "latched"} & set(t["flags"])), (k, t["flags"])
        if prev is not None and t["cls"] not in ("held", "allowed"):
            floor = 0.0 if prev["slack_mm"] >= 0 else prev["slack_mm"]
            assert t["slack_mm"] >= floor - 1e-9, (k, t["cls"], t["slack_mm"], floor)
            assert t["pred_rod_mm"] >= floor - 1e-9, (k, t["pred_rod_mm"])
        prev = t
    assert any(t["modified"] for t in out)


@pytest.mark.parametrize("name", ["fear1", "side_to_side_sway"])
def test_causal_speed_bound(name):
    """Output step <= max(speed_factor x the request's peak step over the speed window, release floor)."""
    m, cfg, f, out = _causal(name)
    dt = 1.0 / cfg.rate_hz
    win = int(round(0.5 * cfg.rate_hz))
    req = [t["request_body_pose"] for t in out]
    steps = [0.0] + [pose_delta(a, b)[0] * 1e3 for a, b in zip(req, req[1:])]
    for k in range(1, len(out)):
        if out[k]["cls"] in ("held",):
            continue
        cap = max(max(steps[max(1, k - win + 1):k + 1] or [0.0]) * cfg.speed_factor, cfg.release_mm_s * dt)
        d = pose_delta(out[k - 1]["body_pose"], out[k]["body_pose"])[0] * 1e3
        assert d <= cap * (1 + 1e-6) + 1e-9, (k, d, cap)


def test_deadline_holds_and_latches():
    m = load_move("fear1")
    f = build_v2(V2Config(rate_hz=_rate(m)), causal=True)
    for k in range(20):
        f.step(np.asarray(m.head[k], float), float(m.body_yaw[k]), float(m.t[k]), m.name)
    held = f.last["pose"]
    f.set_budget(deadline_s=1e-9, max_queries=600)
    flags = []
    for k in range(20, 25):
        pose, by, cls, slack, fl = f.step(np.asarray(m.head[k], float), float(m.body_yaw[k]), float(m.t[k]), m.name)
        np.testing.assert_allclose(pose, held)  # never a pose that has not passed the gate
        assert cls == "fallback"
        flags.append(fl)
    assert "deadline" in flags[0] and f.latched and "latched" in flags[-1]
    f.set_budget(deadline_s=None, max_queries=600)
    f.reset()
    pose, *_ = f.step(np.asarray(m.head[30], float), float(m.body_yaw[30]), 0.0, m.name)
    assert not f.latched


def test_log_mode_passes_the_request_through():
    m = load_move("helpful1")
    f = build_v2(V2Config(rate_hz=_rate(m)), causal=True, mode="log")
    for k in range(len(m.t)):
        pose, by, cls, slack, fl = f.step(np.asarray(m.head[k], float), float(m.body_yaw[k]), float(m.t[k]), m.name)
        assert "log" in fl and by == float(m.body_yaw[k])
    assert f.failures == 0


def test_budget_never_returns_an_unchecked_pose():
    """A tiny query cap: ticks run out of budget, hold or keep a checked candidate, and do not latch."""
    _, _, f, out = _causal("dying1", max_queries=5)
    assert any("budget" in t["flags"] for t in out)
    assert not f.latched and f.failures == 0
    prev = None
    for t in out:
        if prev is not None and t["cls"] not in ("held", "fallback"):
            floor = 0.0 if prev["slack_mm"] >= 0 else prev["slack_mm"]
            assert t["slack_mm"] >= floor - 1e-9
        prev = t


def test_parameter_file_is_shared(tmp_path):
    """Python and native read the same file; a per-region bias and a per-rod parameter take effect in both."""
    from reachy_collision.filter_v2 import CONFIG_PATH

    src = json.loads(CONFIG_PATH.read_text())
    src["head_bias_mm"]["45"] = 7.5
    src["rod_margin_mm"][4] = 1.5
    p = tmp_path / "v2.json"
    p.write_text(json.dumps(src))
    cfg = V2Config.from_file(p)
    assert cfg.head_bias_mm[45.0] == 7.5 and cfg.rod_param("rod_margin_mm")[4] == 1.5
    f = FilterV2(cfg)
    nf = build_v2(cfg)
    w = np.array([math.cos(math.radians(45)), math.sin(math.radians(45)), 0.0])
    assert f.bias(w) == pytest.approx(7.5)
    T = np.eye(4)
    T[:3, 3] = [0.01, 0.0, -0.01]
    assert nf.regional(T)[1] == pytest.approx(f.regional(T)[1], abs=1e-9)


def test_cascade_stage1_is_conservative():
    """Stage 1 never reports more distance or regional slack than the exact queries (sampled poses, deep ones
    included; native/cascade_check.py runs the whole library and the sweeps)."""
    from cascade_check import check

    r = check(["dying1", "side_peekaboo", "dance2", "sweep_tilt_circle"], every=4, perturb=2)
    assert r["poses"] > 1000
    assert r["dist_viol"] == 0 and r["reg_viol"] == 0, r


@pytest.mark.parametrize("name", ["side_peekaboo", "dance2"])
def test_cascade_changes_cost_only(name):
    """With and without the cascade (no budget), the causal outputs are identical: stage 1 only settles
    decisions the exact queries would take the same way."""
    _, _, f0, a = _causal(name, cascade=False, max_queries=None)
    _, _, f1, b = _causal(name, max_queries=None)
    for x, y in zip(a, b):
        np.testing.assert_array_equal(np.asarray(x["body_pose"]), np.asarray(y["body_pose"]))
    calls, accepts, exact = f1.cascade_stats
    assert accepts > 0 and f1.calls < f0.calls / 2


def test_bench_cli(capsys, tmp_path):
    """The offline timing bench (python -m reachy_mini_safeshell.bench) runs and writes its JSON."""
    from reachy_collision.bench import main

    out = tmp_path / "bench.json"
    assert main(["--moves", "yes1", "--json", str(out)]) == 0
    text = capsys.readouterr().out
    assert "GJK/EPA queries per tick" in text and "cascade:" in text
    d = json.loads(out.read_text())
    assert d["summary"]["all"]["n"] > 100 and d["moves"][0]["move"] == "yes1"
