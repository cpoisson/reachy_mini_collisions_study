# ruff: noqa
"""Replay the 107 library moves through Predictive clearance, whole move (protect, now adjust) and live (SafePoseFilter's native
filter at 50 Hz, max_queries 600, seeded on the move's first pose, untagged), and dump per-move figures.

    python replay.py OUT.json [--tagged-baseline BASE.json] [--only name,name]

Run once on main (before) and once on the branch (after); compare.py reads both. Offline, nothing sent anywhere.
"""
import argparse
import json
import os
import platform
import sys
import time

import numpy as np

os.environ.setdefault("HF_HUB_OFFLINE", "1")
from reachy_mini_safeshell._core._cache import reachy_mini_dir  # noqa: E402
from reachy_mini_safeshell._core._ext import native  # noqa: E402
from reachy_mini_safeshell._core.check import library_names  # noqa: E402
from reachy_mini_safeshell._core.geometry import get_profile  # noqa: E402
from reachy_mini_safeshell._core.moves import load_move  # noqa: E402

# named FilterV2 up to 0.1.0a3, and so in the "before" build
PredictiveFilter = getattr(native, "PredictiveFilter", None) or native.FilterV2
THREE = ("waiting", "mini-deep-sleep", "toc-toc-toc")
PROF = get_profile("pollen-fine")
RM = str(reachy_mini_dir())
W = 3  # 60 ms at 50 Hz


def closing(g, mask):
    g = np.asarray(g, float)
    v = np.full(len(g), np.nan)
    v[W:] = (g[:-W] - g[W:]) / (W * 0.02)
    v = v[mask]
    v = v[np.isfinite(v)]
    return float(v.max()) if len(v) else None


def stats(x):
    x = np.asarray(x, float)
    return [float(np.percentile(x, 50)), float(np.percentile(x, 99)), float(x.max())]


def pred(body):
    p = PredictiveFilter(PROF.native(), RM).predict_move(np.asarray(body, float))
    rod = np.asarray(p["rod_c"]) - np.clip(0.1 * (np.asarray(p["rod_v"]) - 20.0), 0.0, 8.0)
    return np.asarray(p["head"], float), np.asarray(p["head_rule"], float), np.nanmin(rod, axis=1)


def summary(m, pose, body, req_gap, out_gap, allowed, cost, queries):
    allowed = np.asarray(allowed, bool)
    ph, hr, rod = pred(body)
    shift = np.linalg.norm(np.asarray(pose)[:, :3, 3] - m.head[:, :3, 3], axis=1) * 1e3
    tog = int(np.sum(allowed[1:] != allowed[:-1]))
    band = np.asarray(req_gap) < 6.0
    return dict(
        frames=len(pose), any_allowed=bool(allowed.any()), allowed_frames=int(allowed.sum()), toggles=tog,
        band_not_allowed=int(np.sum(band & ~allowed)), req_gap_min=float(np.nanmin(req_gap)),
        out_gap_min=float(np.nanmin(out_gap)), shift_max=float(shift.max()), z_out_min=float(np.asarray(pose)[:, 2, 3].min() * 1e3),
        head_contacts=int(np.sum(hr < 0)), head_rule_min=float(np.nanmin(hr)), pred_head_min=float(np.nanmin(ph)),
        rod_contacts=int(np.sum(rod < 0)), rod_min=float(np.nanmin(rod)),
        vclose_out_allowed=closing(out_gap, allowed), vclose_pred_allowed=closing(ph, allowed),
        cost_us=stats(np.asarray(cost) * 1e6), queries=stats(queries))


def protect_run(m, tag):
    rate = 1.0 / float(np.median(np.diff(m.t)))
    f = PredictiveFilter(PROF.native(), RM, overrides=json.dumps({"rate_hz": rate}))
    t0 = time.perf_counter()
    r = f.run(np.ascontiguousarray(m.head, float), [float(x) for x in m.body_yaw], tag)
    wall = time.perf_counter() - t0
    allowed = ["allowed" in fl for fl in r["flags"]]
    s = summary(m, r["pose"], r["body_pose"], r["request_head_mm"], r["target_head_mm"], allowed, r["cost_s"], r["queries"])
    s.update(shaping_s=float(r["shaping_s"]), wall_s=wall)
    return s, r


def live_run(m, tag, seeded=True):
    f = PredictiveFilter(PROF.native(), RM, causal=True, overrides=json.dumps(dict(rate_hz=50.0, max_queries=600)))
    if seeded:
        try:
            f.seed_measured(np.ascontiguousarray(m.head[0], float), float(m.body_yaw[0]))
        except ValueError:  # first pose out of reach: the request seeds (as the daemon hook does)
            seeded = False
    pose, body, rq, og, al, cost, q, nos = [], [], [], [], [], [], [], 0
    for k in range(len(m.t)):
        out, by, cls, slack, flags = f.step(np.ascontiguousarray(m.head[k], float), float(m.body_yaw[k]), float(m.t[k]), tag)
        last = f.last
        if not np.isfinite(out).all():
            nos += 1
            out = pose[-1] if pose else m.head[k]
        pose.append(np.asarray(out))
        b = np.asarray(last["body_pose"])
        body.append(b if np.isfinite(b).all() else (body[-1] if body else np.eye(4)))
        rq.append(last["request_head_mm"])
        og.append(last["target_head_mm"])
        al.append("allowed" in flags)
        cost.append(last["cost_s"])
        q.append(last["queries"])
    s = summary(m, np.asarray(pose), body, rq, og, al, cost, q)
    s["no_output"] = nos
    s["seeded"] = seeded
    return s, dict(pose=np.asarray(pose), allowed=al, req_gap=rq, out_gap=og)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("--tagged-baseline")
    ap.add_argument("--only")
    a = ap.parse_args()
    names = [n.split(":", 1)[1] for n in library_names()]
    if a.only:
        names = [n for n in names if n in a.only.split(",")]
    rows = {}
    base = {}
    for i, n in enumerate(names):
        m = load_move(n)
        row = {}
        row["protect"], r = protect_run(m, n)  # main: the name list applies; branch: the tag is ignored
        row["live"], lv = live_run(m, None)
        if n in THREE:
            row["live_tagged"], lt = live_run(m, n)
            row["live_unseeded"], _ = live_run(m, None, seeded=False)
            row["live_tagged_unseeded"], _ = live_run(m, n, seeded=False)
            base[n] = dict(
                protect=dict(xyz=np.round(np.asarray(r["pose"])[:, :3, 3] * 1e3, 3).tolist(),
                             gap=np.round(np.asarray(r["target_head_mm"], float), 3).tolist()),
                live=dict(xyz=np.round(lt["pose"][:, :3, 3] * 1e3, 3).tolist(),
                          gap=np.round(np.asarray(lt["out_gap"], float), 3).tolist()))
        rows[n] = row
        print(f"{i + 1}/{len(names)} {n} protect allowed={row['protect']['any_allowed']} shift={row['protect']['shift_max']:.1f}"
              f" live shift={row['live']['shift_max']:.1f} toggles={row['live']['toggles']}", file=sys.stderr, flush=True)
    meta = dict(machine=f"{platform.system()} {platform.machine()} {platform.processor()}", python=sys.version.split()[0],
                note="per-tick cost measured in Rust (cost_s) on this machine, not on the CM4")
    json.dump(dict(meta=meta, moves=rows), open(a.out, "w"), indent=1)
    if a.tagged_baseline and base:
        json.dump(dict(_doc="Output of main (25a00d3) with the move's name as tag: protect (FilterV2.run) and live "
                            "(causal, 50 Hz, max_queries 600, seeded on the first pose). xyz: head position [mm] per "
                            "frame; gap: the output's head clearance [mm] (pollen-fine).", moves=base),
                  open(a.tagged_baseline, "w"))


if __name__ == "__main__":
    main()
