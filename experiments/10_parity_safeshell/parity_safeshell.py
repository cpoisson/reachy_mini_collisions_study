"""Parity of reachy-mini-safeshell's Rust filter v2 with this study's Python filter v2 (cpoisson/reachy-mini-safeshell#3).

The package is Rust only; this study keeps the Python filter as the reference. This script installs nothing: run it
in an environment that has this study's requirements, its native crate (for the parry geometry of the Python
filter, as experiments/08_native_cost/v2_parity.py) and the package from the branch under test::

    pip install <checkout of reachy-mini-safeshell>
    pip install ./experiments/08_native_cost
    HF_HUB_OFFLINE=1 python experiments/10_parity_safeshell/parity_safeshell.py               # -> experiments/10_parity_safeshell/results/parity_safeshell.{txt,json}
    HF_HUB_OFFLINE=1 python experiments/10_parity_safeshell/parity_safeshell.py --golden OUT  # only the golden vectors the package pins (its crates/safeshell/tests/data/golden_predictive.json)

Both sides use the same rim60 pieces (assets/meshes/shell_rim_60; the package ships no such shape, ``rim60_profile``
hands it the pieces), the same parameter file
(reachy_collision/filter_v2_config.json) and the same coupled tracking model (experiments/03_lag_tracking/results/tracking_model.json, passed
inline). The package can saturate the targets at the joint limits before the tracking model (``saturate_targets``,
as the motors do); the Python filter does not. The main comparison runs the package's default (no saturation, as
the reference); a second column runs with saturation, judged by both tracking models.

1. **Building blocks**, exact up to round-off: the coupled step responses, the rim band of the shell opening, the
   predicted measured poses of each request (head clearance, head approach speed, head rule, rod distances, rod
   approach speeds, rod criterion), the head and rod requirements.
2. **Whole moves** (full mode, the labelled moves, a library sample and the limit sweeps): outputs (class differs or
   > 0.1 mm / 0.1 deg: "off"), and the safety metrics of each output, evaluated with the Python predict_move: min
   predicted head-rule slack, min rod criterion, min target clearance, and the verdicts (predicted head contact,
   predicted rod contact). Parity is judged on the safety metrics and the verdicts. Outputs that differ are
   explained by the Python filter's own sensitivity: the same filter with the request moved by 1 nm.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
# the study at the end of the path, so that nothing in the checkout shadows the installed package
sys.path[:] = [p for p in sys.path if Path(p or ".").resolve() not in (ROOT, Path(__file__).resolve().parent)] + [str(ROOT)]

TOL_MM, TOL_DEG = 0.1, 0.1
LIBRARY = ["proud3", "relief1", "irritated1", "scared1", "sad2", "furious1", "enthusiastic2", "calming1",
           "jackson_square", "grid_snap", "neck_recoil", "dizzy_spin", "chicken_peck", "toc-toc-toc", "wake-mini-up"]
CONFIG = ROOT / "reachy_collision/filter_v2_config.json"


@lru_cache(maxsize=1)
def rim60_profile():
    """The study's rim60 pieces as a geometry of the package, which uses Pollen's fine meshes: its own exact head hull
    and frames, with the shell replaced."""
    from reachy_mini_safeshell._core.geometry import Piece, get_profile

    pieces = sorted((ROOT / "assets/meshes/shell_rim_60").glob("piece_*.stl"))
    assert len(pieces) == 60, pieces
    return replace(get_profile("pollen-fine"), name="rim60", shell=[Piece(p.stem, [p], np.eye(4)) for p in pieces],
                   sha256="", description="the study's rim60 pieces", _native=None)


def rust(rate_hz: float, saturate: bool = False):
    """The package's Predictive clearance (whole move known) on the study's parameter file and tracking model."""
    import reachy_mini_safeshell as ss
    from reachy_mini_safeshell._core._cache import reachy_mini_dir
    from reachy_mini_safeshell._core._ext import native

    from reachy_collision.filter_v2 import V2Config, load_track_model

    assert "site-packages" in ss.__file__, f"not the installed package: {ss.__file__}"
    cfg = V2Config()
    over = dict(rate_hz=rate_hz, saturate_targets=saturate, track_model=load_track_model(cfg.track_model),
                track_model_rods=load_track_model(cfg.track_model_rods))
    return native.PredictiveFilter(rim60_profile().native(), str(reachy_mini_dir()), str(CONFIG),
                                   overrides=json.dumps(over))


def safety_rs(f_py, nf, body_poses):
    """The same metrics with the package's own predict_move (its tracking model as configured: saturated targets in
    the default), the target clearance from the Python geometry."""
    from reachy_collision.filter_v2 import ROD_CONTACT_CAP_MM, ROD_CONTACT_TAU_S, ROD_CONTACT_VCAP_MM_S

    p = nf.predict_move(np.asarray(body_poses, float))
    need = np.minimum(ROD_CONTACT_TAU_S * np.maximum(p["rod_v"] - ROD_CONTACT_VCAP_MM_S, 0), ROD_CONTACT_CAP_MM)
    hr, rod = float(np.nanmin(p["head_rule"])), float(np.nanmin(np.min(p["rod_c"] - need, axis=1)))
    tgt = float(min(f_py.head.contact(np.asarray(T, float))[0] for T in body_poses))
    return dict(head_rule=hr, rod=rod, target=tgt, head_contact=hr < 0, rod_contact=rod < 0)


def safety(f_py, body_poses):
    """Safety metrics of a body-pose sequence, with the Python predict_move: (min head-rule slack, min rod
    criterion, min target clearance [mm]) and the verdicts (head contact, rod contact)."""
    from reachy_collision.filter_v2 import predict_move

    p = predict_move(f_py, [np.asarray(T, float) for T in body_poses])
    hr = float(np.nanmin(p["head_rule"]))
    rod = float(np.nanmin(p["rod"]))
    tgt = float(min(f_py.head.contact(np.asarray(T, float))[0] for T in body_poses))
    return dict(head_rule=hr, rod=rod, target=tgt, head_contact=hr < 0, rod_contact=rod < 0)


# ------------------------------------------------------------------------------------------ building blocks
def blocks() -> dict:
    from reachy_mini_safeshell._core._cache import reachy_mini_dir
    from reachy_mini_safeshell._core._ext import native

    from reachy_collision.filter_v2 import FilterV2, V2Config, coupled_step_response, load_track_model, predict_move
    from reachy_collision.frames import world_to_body
    from reachy_collision.moves import load_move
    from reachy_collision.rod_lip import lip_table

    out = {}
    doc = load_track_model(V2Config().track_model)
    c = doc["coupled"]
    G = coupled_step_response(c["A"], c["B"], c["d"], 0.02, 60)
    Gr = np.asarray(native.step_responses(json.dumps(doc), 0.02, 60)).transpose(1, 2, 0)
    out["step_response_max_abs"] = float(np.max(np.abs(G - Gr)))
    a, b = lip_table(), np.asarray(native.lip_table(str(reachy_mini_dir())))
    fin = np.isfinite(a)
    out["lip_table_nan_same"] = bool(np.array_equal(fin, np.isfinite(b)))
    out["lip_table_max_abs_mm"] = float(np.max(np.abs(a[fin] - b[fin])) * 1e3)
    f_py = FilterV2(V2Config())
    f_rs = rust(50.0)
    worst = dict(head=0.0, head_v=0.0, head_rule=0.0, rod_c=0.0, rod_v=0.0, rod=0.0)
    need = 0.0
    for name in ["dying1", "dance2", "side_peekaboo", "fear1", "side_to_side_sway", "curious1"]:
        m = load_move(name)
        bp = [world_to_body(H, float(by)) for H, by in zip(m.head, m.body_yaw)]
        pp = predict_move(f_py, bp)
        pr = f_rs.predict_move(np.asarray(bp, float))
        from reachy_collision.filter_v2 import ROD_CONTACT_CAP_MM, ROD_CONTACT_TAU_S, ROD_CONTACT_VCAP_MM_S

        rod_rs = np.min(pr["rod_c"] - np.minimum(ROD_CONTACT_TAU_S * np.maximum(pr["rod_v"] - ROD_CONTACT_VCAP_MM_S, 0),
                                                 ROD_CONTACT_CAP_MM), axis=1)
        for k, (x, y) in dict(head=(pp["head"], pr["head"]), head_v=(pp["head_v"], pr["head_v"]),
                              head_rule=(pp["head_rule"], pr["head_rule"]), rod_c=(pp["rod_c"], pr["rod_c"]),
                              rod_v=(pp["rod_v"], pr["rod_v"]), rod=(pp["rod"], rod_rs)).items():
            x, y = np.asarray(x, float), np.asarray(y, float)
            ok = np.isfinite(x) & np.isfinite(y)
            worst[k] = max(worst[k], float(np.max(np.abs(x[ok] - y[ok]))) if ok.any() else 0.0)
            assert np.array_equal(np.isfinite(x), np.isfinite(y)), (name, k)
        for az in np.arange(0, 360, 2.5):
            for v in (0, 20, 30, 60, 120, 400):
                need = max(need, abs(float(f_py.head_need(az, v)) - f_rs.head_need(float(az), float(v))))
    out["predict_move_max_abs"] = worst
    out["head_need_max_abs_mm"] = need
    rods = max(float(np.max(np.abs(f_py.rod_requirement(np.full(6, v)) - np.array(f_rs.rod_requirement([v] * 6)))))
               for v in (0, 10, 25, 50, 100, 300))
    out["rod_requirement_max_abs_mm"] = rods
    return out


# ------------------------------------------------------------------------------------------ whole moves
def load(name):
    from reachy_collision.moves import load_move

    if name.startswith("sweep"):
        from demo.sweeps import build

        return build(name).move
    return load_move(name)


def job(name):
    from reachy_collision.filter_v2 import FilterV2, V2Config, filter_move
    from reachy_collision.frames import pose_delta

    m = load(name)
    t = time.perf_counter()
    f, py = filter_move(m, tag=m.name)
    t_py = time.perf_counter() - t
    rate = f.cfg.rate_hz
    res = dict(move=name, n=len(py), t_py=t_py)
    sf_py = safety(f, [a.body_pose for a in py])
    res["safety_py"] = sf_py
    for key, sat in (("port", False), ("saturated", True)):
        nf = rust(rate, sat)
        t = time.perf_counter()
        r = nf.run(np.asarray(m.head, float), [float(x) for x in m.body_yaw], m.name)
        dt_rs = time.perf_counter() - t
        dl = da = 0.0
        off, first = 0, None
        for k, a in enumerate(py):
            l, g = pose_delta(a.pose, r["pose"][k])
            dl, da = max(dl, l * 1e3), max(da, math.degrees(g))
            if a.cls != r["cls"][k] or l * 1e3 > TOL_MM or math.degrees(g) > TOL_DEG:
                off += 1
                first = first or (k, a.cls, r["cls"][k], round(a.slack_mm, 3), round(float(r["slack_mm"][k]), 3))
        res[key] = dict(max_mm=dl, max_deg=da, ticks_off=off, first=first, t=dt_rs,
                        safety=safety(f, list(r["body_pose"])))
        if sat:  # the default: also judged by its own (saturated) tracking model, on both outputs
            res[key]["safety_own"] = safety_rs(f, nf, list(r["body_pose"]))
            res[key]["safety_own_py"] = safety_rs(f, nf, [a.body_pose for a in py])
    if res["port"]["ticks_off"]:
        heads = np.array(m.head, float)
        heads[:, 0, 3] += 1e-9
        py2 = FilterV2(V2Config(rate_hz=rate)).run(heads, m.body_yaw, m.name)
        res["sens"] = dict(max_mm=max(pose_delta(a.pose, b.pose)[0] * 1e3 for a, b in zip(py, py2)),
                           max_deg=max(math.degrees(pose_delta(a.pose, b.pose)[1]) for a, b in zip(py, py2)),
                           ticks_off=sum(a.cls != b.cls or pose_delta(a.pose, b.pose)[0] * 1e3 > TOL_MM
                                         or math.degrees(pose_delta(a.pose, b.pose)[1]) > TOL_DEG for a, b in zip(py, py2)),
                           safety=safety(f, [b.body_pose for b in py2]))
    return res


# ------------------------------------------------------------------------------------------ golden vectors
def synthetic():
    """The synthetic moves of the package's Rust tests (crates/safeshell/tests/common/mod.rs, risky_moves): min-jerk
    segments between keyframes (x, y, z [mm], roll, pitch, yaw [deg]) at 50 Hz, body yaw 0."""
    from reachy_collision.frames import pose_from_xyzrpy

    def pose(k):
        return pose_from_xyzrpy(k[0] * 1e-3, k[1] * 1e-3, k[2] * 1e-3, *[math.radians(x) for x in k[3:]])

    def keyframes(keys, seg_s):
        n = round(seg_s * 50.0)
        out = []
        for a, b in zip(keys, keys[1:]):
            for i in range(n):
                u = i / n
                s = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
                out.append(pose([a[c] + s * (b[c] - a[c]) for c in range(6)]))
        out.append(pose(keys[-1]))
        return out

    z = [0.0] * 6
    return {
        "pitch_down": keyframes([z, [0, 0, -10, 0, 35, 0], z], 1.2),
        "pitch_back": keyframes([z, [0, 0, -10, 0, -35, 0], z], 1.2),
        "roll_left": keyframes([z, [0, 0, -8, 35, 0, 0], z], 1.0),
        "roll_right_yaw": keyframes([z, [0, 0, -8, -35, 0, 30], z], 1.0),
        "fast_nod": keyframes([z, [0, 0, -15, 0, 30, 0], [0, 0, 0, 0, -20, 0], [0, 0, -15, 0, 30, 0], z], 0.35),
        "side_sway": keyframes([z, [0, 25, -12, 20, 0, 0], [0, -25, -12, -20, 0, 0], z], 0.6),
    }


def golden(path, geometry):
    """Golden vectors for the package's tests: per synthetic move, the Python predict_move of the request (per tick:
    head clearance, head approach speed, head rule, rod distances, rod criterion) and the safety metrics of the
    Python filter's output; and the coupled step responses of the shipped model."""
    from reachy_collision.filter_v2 import FilterV2, V2Config, coupled_step_response, load_track_model, predict_move

    f = FilterV2(V2Config(), use_native=False, geometry=geometry)
    moves = {}
    for name, poses in synthetic().items():
        p = predict_move(f, poses)
        ticks = f.run(np.asarray(poses), np.zeros(len(poses)), name)
        nan = lambda a: [None if not np.isfinite(x) else float(x) for x in np.asarray(a, float).ravel()]  # noqa: E731
        moves[name] = dict(n=len(poses), head=nan(p["head"]), head_v=nan(p["head_v"]), head_rule=nan(p["head_rule"]),
                           rod_c=[nan(r) for r in p["rod_c"]], rod=nan(p["rod"]),
                           safety=safety(f, [t.body_pose for t in ticks]),
                           modified=int(sum(t.modified for t in ticks)))
    c = load_track_model(V2Config().track_model)["coupled"]
    G = coupled_step_response(c["A"], c["B"], c["d"], 0.02, 40)
    doc = dict(_doc="Golden vectors of the study's Python filter v2 (reachy_collision/filter_v2.py), written by the "
                    "study's experiments/10_parity_safeshell/parity_safeshell.py --golden; see crates/safeshell/tests/predictive.rs.",
               geometry=geometry,
               study_commit=os.popen(f"git -C {ROOT} rev-parse --short HEAD").read().strip(),
               step_response=dict(dt=0.02, n=40, G=G.transpose(2, 0, 1).tolist()), moves=moves)
    Path(path).write_text(json.dumps(doc, indent=0))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--golden", help="write the golden vectors (JSON) to this file")
    ap.add_argument("--geometry", default="pollen-fine", help="shell shape of the golden vectors (--golden)")
    ap.add_argument("--moves", nargs="*")
    a = ap.parse_args()
    from demo.live_core import RISKY, TYPICAL
    from demo.sweeps import NAMES

    if a.golden:
        golden(a.golden, a.geometry)
        return
    b = blocks()
    names = a.moves or list(dict.fromkeys(RISKY + TYPICAL + LIBRARY + list(NAMES)))
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        rows = list(ex.map(job, names))
    L = ["reachy-mini-safeshell (Rust) filter v2, full mode, vs this study's Python filter v2: same rim60 pieces, same "
         "parameter file, same coupled tracking model.", "",
         "Building blocks (max |Rust - Python|):",
         f"  coupled step responses {b['step_response_max_abs']:.2e}; rim band {b['lip_table_max_abs_mm']:.2e} mm "
         f"(NaN pattern {'same' if b['lip_table_nan_same'] else 'DIFFERENT'}); head rule {b['head_need_max_abs_mm']:.2e} mm; "
         f"rod rule {b['rod_requirement_max_abs_mm']:.2e} mm",
         "  predict_move on 6 requests: " + ", ".join(f"{k} {v:.2e}" for k, v in b["predict_move_max_abs"].items()),
         "", f"Whole moves. off: class differs or output > {TOL_MM} mm / {TOL_DEG} deg. Safety (Python predict_move of "
         "each output): min head-rule slack / min rod criterion / min target clearance [mm]; verdict: predicted head "
         "and rod contact.", "port: the package's default (saturate_targets off, as the reference); saturated: the "
         "option saturate_targets on, judged by the Python model and by the saturated model (both outputs).", ""]
    same_v = same_vd = same_vo = 0
    for r in rows:
        sp, s1, s2 = r["safety_py"], r["port"]["safety"], r["saturated"]["safety"]
        so, so_p = r["saturated"]["safety_own"], r["saturated"]["safety_own_py"]
        same_vo += (so_p["head_contact"], so_p["rod_contact"]) == (so["head_contact"], so["rod_contact"])
        v = (sp["head_contact"], sp["rod_contact"])
        same_v += v == (s1["head_contact"], s1["rod_contact"])
        same_vd += v == (s2["head_contact"], s2["rod_contact"])
        L.append(f"{r['move']:22s} {r['n']:5d}  port: max {r['port']['max_mm']:7.3f} mm {r['port']['max_deg']:6.3f} deg off "
                 f"{r['port']['ticks_off']:4d}  safety py {sp['head_rule']:+.2f}/{sp['rod']:+.2f}/{sp['target']:+.2f} "
                 f"rs {s1['head_rule']:+.2f}/{s1['rod']:+.2f}/{s1['target']:+.2f}"
                 f"{'' if v == (s1['head_contact'], s1['rod_contact']) else ' VERDICT DIFF'}"
                 f" | saturated: off {r['saturated']['ticks_off']:4d} safety {s2['head_rule']:+.2f}/{s2['rod']:+.2f}/"
                 f"{s2['target']:+.2f}{'' if v == (s2['head_contact'], s2['rod_contact']) else ' VERDICT DIFF'}"
                 f" (saturated model: py {so_p['head_rule']:+.2f}/{so_p['rod']:+.2f} rs {so['head_rule']:+.2f}/"
                 f"{so['rod']:+.2f}{'' if (so_p['head_contact'], so_p['rod_contact']) == (so['head_contact'], so['rod_contact']) else ' VERDICT DIFF'})"
                 f" | time py {r['t_py']:5.1f} s rs {r['port']['t']:5.2f} s"
                 + (f"  first off: tick {r['port']['first'][0]} {r['port']['first'][1]}->{r['port']['first'][2]} slack "
                    f"{r['port']['first'][3]:+.3f}/{r['port']['first'][4]:+.3f}" if r["port"]["first"] else "")
                 + (f"  | Python vs Python, request moved 1 nm: max {r['sens']['max_mm']:.3f} mm "
                    f"{r['sens']['max_deg']:.3f} deg, off {r['sens']['ticks_off']}, safety "
                    f"{r['sens']['safety']['head_rule']:+.2f}/{r['sens']['safety']['rod']:+.2f}" if r.get("sens") else ""))
    ident = sum(r["port"]["ticks_off"] == 0 for r in rows)
    L += ["", f"{ident}/{len(rows)} moves identical within tolerance (port); verdicts identical on {same_v}/{len(rows)} "
              f"(port) and {same_vd}/{len(rows)} (saturated; {same_vo}/{len(rows)} judged by the saturated model); time py {sum(r['t_py'] for r in rows):.0f} s, "
              f"rs {sum(r['port']['t'] for r in rows):.1f} s"]
    text = "\n".join(L)
    print(text)
    (ROOT / "experiments/10_parity_safeshell/results/parity_safeshell.txt").write_text(text + "\n")
    (ROOT / "experiments/10_parity_safeshell/results/parity_safeshell.json").write_text(json.dumps(dict(blocks=b, moves=rows), indent=1, default=str))


if __name__ == "__main__":
    main()
