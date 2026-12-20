"""The smooth rod-lip model (#56) against the point table: same inputs, same configuration, only the geometry changes.

The model (``reachy_collision.rod_lip``, ``RodLip(geometry="spline")``): a periodic cubic B-spline lip and a
2-segment profile per azimuth, the distance a 1-D minimisation over azimuth within the table's +-8 deg window, the
fit error subtracted. The rod rule of filter v2 (the margin from the approach speed, the per-rod settings) is
unchanged. Parts:

* ``fit``: the fit and its error against Pollen's visual mesh; sections with the model (results/lip_model/, derived
  from the mesh, CC BY-NC-SA).
* ``cascade``: the rod values of the cascade check (experiments/08_native_cost/cascade_check.py: every pose of the
  library and the limit sweeps plus 2 copies moved by up to 12 mm and 12 deg): model against the table, and the
  native stage-1 bounds (built on the table) against the model's values.
* ``filter``: filter v2 (Python, full mode) with each geometry on the 107 library moves, which hold the labelled and
  typical moves: predicted head and rod contacts (each output judged by both geometries), the worst rod criterion,
  expressiveness per move (ticks modified, velocity correlation, amplitude), cost per tick class and the rod test's
  share of it.
* ``runs``: the labelled robot runs (``logs/ui``, not published) under the calibrated contact criterion and the
  per-rod rule: hits stay hits, no-hits stay no-hits, separation margin. Skipped when ``logs/ui`` is absent.

    HF_HUB_OFFLINE=1 python experiments/06_rods/lip_model_eval.py fit cascade filter runs   # results/lip_model/lip_model_eval.{txt,json}
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sys
import time
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
for p in (ROOT, ROOT / "experiments/05_filter_v2", ROOT / "experiments/07_trajectory_optimisation",
          ROOT / "experiments/08_native_cost", ROOT / "experiments/03_lag_tracking", ROOT / "experiments/shared", HERE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

OUT = HERE / "results" / "lip_model"  # derived from Pollen's mesh: CC BY-NC-SA (LICENSE.md there)
FIG = OUT
GEOMETRIES = ("table", "spline", "spline-local")  # spline: the fit error everywhere; spline-local: per azimuth
JUDGES = ("table", "spline")
LABELLED = ["helpful1", "lonely1", "fear1", "headbanger_combo", "dance2", "dance3", "side_to_side_sway", "dying1",
            "side_peekaboo", "waiting", "mini-deep-sleep"]  # as reachy_collision.bench
TYPICAL = ["yes1", "no1", "curious1", "cheerful1", "welcoming2", "laughing2", "understanding2", "thoughtful2",
           "simple_nod", "yeah_nod"]
WATCH = ["side_to_side_sway", "dance2", "dance3", "side_peekaboo", "dying1"]
JOBS = min(12, os.cpu_count() or 1)


# ------------------------------------------------------------------------------------------------ fit
def part_fit():
    from reachy_collision.rod_lip import lip_model, lip_table, shell_section, shell_triangles

    m = lip_model()
    res = dict(m.stats, fit_error_mm=m.fit_error_mm)
    lines = [f"Fit (Pollen's visual mesh, one shell): {m.stats['n_ctrl']} control points per B-spline, profile fitted "
             f"every {m.stats['fit_step_deg']} deg under the inner face of the neighbours within "
             f"{m.stats['erode_deg']} deg, checked on {m.stats['samples']:,} samples of the inner face "
             f"(every {m.stats['fit_step_deg'] / 2} deg, {m.stats['depth_step_mm']} mm in depth, to 26 mm below the crest)",
             f"  largest distance of a mesh sample on the axis side of the model (added to the margin): "
             f"{m.fit_error_mm:.3f} mm, at {m.stats['inward_mm']['at_deg']:.2f} deg, "
             f"{m.stats['inward_mm']['at_depth_mm']:.1f} mm below the crest; samples on that side "
             f"{100 * m.stats['inward_mm']['share_inside']:.2f} %, p99.9 {m.stats['inward_mm']['p999']:.3f} mm",
             f"  gap between the model and the mesh (model inside, mm): p50 {m.stats['outward_gap_mm']['p50']:.2f}, "
             f"p90 {m.stats['outward_gap_mm']['p90']:.2f}, p99 {m.stats['outward_gap_mm']['p99']:.2f}, "
             f"max {m.stats['outward_gap_mm']['max']:.2f} (at the crest corner, above the lip)",
             f"  knee depth below the crest: {m.stats['knee_depth_mm']['min']:.1f} to "
             f"{m.stats['knee_depth_mm']['max']:.1f} mm (median {m.stats['knee_depth_mm']['p50']:.1f}); the top point "
             f"is {m.top_up_mm:.2f} mm above the crest spline"]
    # figure: the 8 sections with the table and the model's profile
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    FIG.mkdir(parents=True, exist_ok=True)
    P = shell_triangles()
    L = lip_table() * 1e3
    where = {0: "right", 45: "front-right", 90: "front", 135: "front-left", 180: "left", 225: "back-left",
             270: "back", 315: "back-right"}
    fig, axs = plt.subplots(2, 4, figsize=(16, 9))
    for a, d in zip(axs.flat, where):
        seg, rr = shell_section(P, d)
        A, K, B = (x * 1e3 for x in m.profile(np.radians(np.array([d], float))))
        rk = math.hypot(K[0, 0], K[0, 1])
        for s, z in zip(rr * 1e3, seg[:, :, 2] * 1e3):
            a.plot(s, z, "k-", lw=0.7)
        rt = np.hypot(L[d, :, 0], L[d, :, 1])
        a.plot(rt, L[d, :, 2], "b.", ms=3, label="table (lip, wall every mm)")
        a.plot([math.hypot(*X[0, :2]) for X in (A, K, B)], [X[0, 2] for X in (A, K, B)], "r-", lw=1.2,
               label="model (2 segments)")
        a.plot(rk, K[0, 2], "ro", ms=4)
        a.set_xlim(rk - 6, rk + 14)
        a.set_ylim(K[0, 2] - 27, K[0, 2] + 6)
        a.set_aspect("equal")
        a.grid(alpha=0.3)
        a.set_title(f"{d}° ({where[d]})")
        a.set_xlabel("distance from the shell axis [mm]")
    axs[0, 0].set_ylabel("z [mm]")
    axs[0, 0].legend(fontsize=7, loc="lower left")
    fig.suptitle("Rim of the shell opening: Pollen's visual mesh (black), the rod test's table (blue), the smooth "
                 "model (red, knee dot)")
    fig.tight_layout()
    fig.savefig(FIG / "sections_model.png", dpi=100)
    # zoom on the top 6 mm: where the lip is
    fig, axs = plt.subplots(2, 4, figsize=(16, 8))
    for a, d in zip(axs.flat, where):
        seg, rr = shell_section(P, d)
        A, K, B = (x * 1e3 for x in m.profile(np.radians(np.array([d], float))))
        rk = math.hypot(K[0, 0], K[0, 1])
        for s, z in zip(rr * 1e3, seg[:, :, 2] * 1e3):
            a.plot(s, z, "k.-", lw=0.7, ms=2)
        rt = np.hypot(L[d, :, 0], L[d, :, 1])
        a.plot(rt, L[d, :, 2], "b.", ms=5)
        a.plot([math.hypot(*X[0, :2]) for X in (A, K, B)], [X[0, 2] for X in (A, K, B)], "r-", lw=1.2)
        a.set_xlim(rk - 1.5, rk + 4.5)
        a.set_ylim(A[0, 2] - 7, A[0, 2] + 1)
        a.set_aspect("equal")
        a.grid(alpha=0.3)
        a.set_title(f"{d}° ({where[d]}), top 7 mm")
    fig.tight_layout()
    fig.savefig(FIG / "sections_model_top.png", dpi=100)
    plt.close("all")
    return res, lines


# -------------------------------------------------------------------------------------------- cascade
def _cascade_job(args):
    name, perturb, seed = args
    from cascade_check import perturbed, poses_of
    from glue import build_v2
    from reachy_collision.rod_lip import RodLip

    f = build_v2(causal=True)
    S, T0 = RodLip(geometry="spline"), RodLip()
    rng = np.random.default_rng([seed, zlib.crc32(name.encode())])
    rows = []
    for T in poses_of(name):
        for P in [T] + [perturbed(T, rng) for _ in range(perturb)]:
            P = np.ascontiguousarray(P, float)
            rb = f.rod_lower_bounds(P)
            if rb is None:
                continue
            q = T0.joints(P)
            if q is None:
                continue
            lb6, val6, ex6 = (np.asarray(x, float) for x in rb)
            tab = T0.per_rod(P, q)[0]
            sp = S.per_rod(P, q)[0]
            low, top, _ = S.rods.ends(P, q)
            rows.append(np.c_[lb6, val6, ex6, tab, sp, _crosses(S.model, low, top)])
    return name, (np.concatenate(rows) if rows else np.zeros((0, 6)))


def _crosses(model, low, top, n=81):
    from reachy_collision.rod_lip import BAND_MM

    """Per rod, whether its centre line passes outside the model's band (through the wall: a deep contact, where
    an unsigned distance to the band means nothing)."""
    X = low[:, None, :] + np.linspace(0, 1, n)[None, :, None] * (top - low)[:, None, :]
    th = np.arctan2(X[..., 1], X[..., 0])
    r, z = np.hypot(X[..., 0], X[..., 1]) * 1e3, X[..., 2] * 1e3
    rA, dK, rK, rB, cz = model.params(th)
    zA, zK, zB = cz + model.top_up_mm, cz - dK, cz - BAND_MM
    rm = np.where(z >= zK, rK + (rA - rK) * (z - zK) / (zA - zK), rB + (rK - rB) * (z - zB) / (zK - zB))
    return np.any((z <= zA) & (z >= zB) & (r > rm), axis=1).astype(float)


def part_cascade(quick=False):
    from demo import sweeps
    from reachy_collision.moves import dance_names, emotion_names
    from reachy_collision.rod_lip import lip_model

    m = lip_model()
    names = (["dying1", "side_peekaboo", "dance2", "lonely1", "sweep_tilt_circle"] if quick
             else emotion_names() + dance_names() + list(sweeps.NAMES))
    with ProcessPoolExecutor(JOBS) as ex:
        data = dict(ex.map(_cascade_job, [(n, 2, 0) for n in names]))
    X = np.concatenate(list(data.values()))
    lb, val, ex6, tab, sp, cross = X.T
    near = (tab < 20.0) & (cross == 0)
    near15 = (tab < 15.0) & (cross == 0)
    bind = (tab < 8.3) & (cross == 0)  # the rod rule asks at most 8 mm + 0.3 mm margin: above, a value never binds
    diff = sp - tab
    same_tab = float(np.max(np.abs(tab - ex6)[ex6 < 15.0])) if np.any(ex6 < 15.0) else math.nan
    viol = (lb > sp + 1e-9) & (cross == 0)
    res = {"rod_values": int(len(X)), "within_20mm": int(near.sum()), "through_the_wall": int(cross.sum()),
           "python_table_vs_native_exact_max_abs_mm_within_15": same_tab,
           "spline_minus_table_mm_within_20": {k: float(v) for k, v in zip(
               ("min", "p1", "p50", "p99", "max"), np.percentile(diff[near], [0, 1, 50, 99, 100]))},
           "spline_above_table_plus_fit_error": int(np.sum(diff[near] > m.fit_error_mm + 1e-9)),
           "spline_above_table_within_15": int(np.sum(diff[near15] > 0)),
           "spline_above_table_plus_fit_error_where_binding": int(np.sum(diff[bind] > m.fit_error_mm + 1e-9)),
           "spline_above_table_where_binding": int(np.sum(diff[bind] > 0)),
           "spline_minus_table_max_where_binding": float(diff[bind].max()),
           "stage1_bound_above_spline": int(viol.sum()),
           "stage1_bound_above_spline_within_20": int(np.sum(viol & near)),
           "stage1_max_excess_mm": float(np.max((lb - sp)[cross == 0])),
           "stage1_max_excess_mm_within_20": float(np.max((lb - sp)[near])),
           "stage1_bound_minus_spline_p99_mm_where_violated": float(np.percentile((lb - sp)[viol], 99)) if viol.any() else 0.0,
           }
    lines = [f"Cascade rod values ({len(names)} moves and sweeps, every pose + 2 moved copies): {len(X):,} rod values; "
             f"{int(cross.sum()):,} rods pass through the wall (moved copies deep inside the shell: left out of the "
             f"comparisons, the distance to the band means nothing there); {int(near.sum()):,} others within 20 mm of "
             "the band (table)",
             f"  Python table against the native exact window distance (within 15 mm): max |diff| {same_tab:.2e} mm",
             "  model - table within 20 mm [mm]: " + ", ".join(
                 f"{k} {v:+.3f}" for k, v in res["spline_minus_table_mm_within_20"].items()),
             f"  model above table + fit error ({m.fit_error_mm:.3f} mm): {res['spline_above_table_plus_fit_error']} "
             f"values; model above table within 15 mm: {res['spline_above_table_within_15']}; where a value can bind (table "
             f"< 8.3 mm, the rule's largest requirement): above table + fit error {res['spline_above_table_plus_fit_error_where_binding']}, "
             f"above table {res['spline_above_table_where_binding']}, largest model - table {res['spline_minus_table_max_where_binding']:+.3f} mm",
             f"  native stage-1 bound (built on the table) above the model's value: {int(viol.sum()):,} values "
             f"({res['stage1_bound_above_spline_within_20']:,} within 20 mm), largest excess {res['stage1_max_excess_mm']:.2f} mm "
             f"({res['stage1_max_excess_mm_within_20']:+.2f} within 20 mm)"]
    return res, lines


# ------------------------------------------------------------------------------------------- filter
def _offset_lip(f, mm):
    """Control: the table with every rod distance lowered by ``mm`` (no geometry change, a uniform margin)."""
    per_rod = f.lip.per_rod

    def shifted(*a, **k):
        r = per_rod(*a, **k)
        return None if r is None else (r[0] - mm, *r[1:])

    f.lip.per_rod = shifted


def _filter_job(args):
    name, geometry = args
    offset = None
    if geometry.startswith("table-"):  # control runs: the table lowered by a constant
        geometry, offset = "table", float(geometry[6:])
    from optimize_trajectory import deviation, expressiveness
    from reachy_collision.filter_v2 import FilterV2, V2Config, predict_move
    from reachy_collision.frames import xyzrpy_from_pose
    from reachy_collision.moves import load_move

    move = load_move(name)
    rate = 1.0 / float(np.median(np.diff(move.t)))
    f = FilterV2(V2Config(rate_hz=rate, rod_lip_geometry=geometry))
    if offset is not None:
        _offset_lip(f, offset)
    judges = {g: FilterV2(V2Config(rate_hz=rate, rod_lip_geometry=g)) for g in JUDGES}
    # rod-test time, per tick of the gate (the shaping pass before the ticks is counted apart)
    acc = {"s": 0.0, "n": 0}
    per_rod = f.lip.per_rod

    def timed(*a, **k):
        t = time.perf_counter()
        try:
            return per_rod(*a, **k)
        finally:
            acc["s"] += time.perf_counter() - t
            acc["n"] += 1

    f.lip.per_rod = timed
    marks = []
    tick = f._tick

    def tick_timed(*a, **k):
        s0, n0 = acc["s"], acc["n"]
        r = tick(*a, **k)
        marks.append((acc["s"] - s0, acc["n"] - n0))
        return r

    f._tick = tick_timed
    t0 = time.perf_counter()
    ticks = f.run(move.head, move.body_yaw, move.name)
    total_s = time.perf_counter() - t0
    gate_rod_s = sum(m[0] for m in marks)
    gate_s = sum(t.cost_s for t in ticks)
    classes = [t.cls for t in ticks]
    rod_tick = [None] + marks  # tick 0 has no _tick call
    out = {"move": name, "geometry": args[1], "ticks": len(ticks), "allowed": name in f.cfg.allow_tags,
           "cost": {"total_s": total_s, "gate_s": gate_s, "rod_s_all": acc["s"], "rod_calls_all": acc["n"],
                    "rod_s_gate": gate_rod_s,
                    "per_tick": [[c, t.cost_s, (rt[0] if rt else 0.0), (rt[1] if rt else 0)]
                                 for c, t, rt in zip(classes, ticks, rod_tick)]}}
    f.lip.per_rod = per_rod
    variants = {"original": [t.request_body_pose for t in ticks], "out": [t.body_pose for t in ticks]}
    axes = {k: {"axes": np.array([xyzrpy_from_pose(T) for T in v]), "body_yaw": np.zeros(len(v))}
            for k, v in variants.items()}
    for k, v in variants.items():
        r = {}
        for g, judge in judges.items():
            p = predict_move(judge, v)
            r[g] = {"min_rod_criterion_mm": float(np.nanmin(p["rod"])), "min_rod_gate_mm": float(np.nanmin(p["rod_gate"])),
                    "min_head_rule_mm": float(np.nanmin(p["head_rule"])),
                    "min_rod_c_mm": float(np.nanmin(p["rod_c"])),
                    "pred_rod_contact": bool(np.nanmin(p["rod"]) < 0),
                    "pred_head_contact": bool(np.nanmin(p["head_rule"]) < -0.1)}
        if k == "out":
            d = deviation(axes["original"], axes[k])
            ex = expressiveness(axes["original"], axes[k])
            moving = [a for a in ex if a != "body_yaw" and ex[a]["range"] > 2.0]
            r.update({"ticks_modified": int(d["ticks_over_1mm_1deg"]), "max_dev_mm": d["max_mm"], "max_dev_deg": d["max_deg"],
                      "vel_corr_mean": float(np.mean([ex[a]["vel_corr"] for a in moving])) if moving else 1.0,
                      "amplitude_ratio": {a: ex[a]["amplitude_ratio"] for a in ex if a != "body_yaw"},
                      "range_mm_deg": {a: ex[a]["range"] for a in ex if a != "body_yaw"},
                      "classes": {c: classes.count(c) for c in sorted(set(classes))}})
        out[k] = r
    return out


def part_filter(names=None):
    from reachy_collision.moves import dance_names, emotion_names
    from reachy_collision.rod_lip import lip_model

    lip_model()  # fit once (disk cache) before the workers start
    names = names or emotion_names() + dance_names()
    jobs = [(n, g) for n in names for g in GEOMETRIES]
    with ProcessPoolExecutor(JOBS) as ex:
        rows = list(ex.map(_filter_job, jobs))
    by = {}
    for r in rows:
        by.setdefault(r["move"], {})[r["geometry"]] = r
    return summarise_filter(by)


def summarise_filter(by):
    lines, res = [], {"moves": {}}
    names = sorted(by)
    G = [g for g in GEOMETRIES if all(g in by[n] for n in names)]
    for n in names:
        res["moves"][n] = {g: {k: v for k, v in by[n][g].items() if k != "cost"} for g in G}

    def contacts(g_out, judge, kind):
        return sorted(n for n in names if not by[n][g_out]["allowed"] and by[n][g_out]["out"][judge][kind])

    lines.append("Filter v2 (Python, full mode) with each geometry (table; spline = the model, its largest fit error "
                 "everywhere; spline-local = the fit error of each azimuth), 107 library moves (which hold the labelled "
                 "and typical moves); each output judged by the table and by the model; retract poses (G6) left out")
    for g in G:
        for j in JUDGES:
            hc, rc = contacts(g, j, "pred_head_contact"), contacts(g, j, "pred_rod_contact")
            lines.append(f"  {g:12s} output judged by the {j:6s}: predicted head contacts {len(hc)} {hc if hc else ''}, "
                         f"rod contacts {len(rc)} {rc if rc else ''}")
            res[f"contacts_{g}_by_{j}"] = {"head": hc, "rod": rc}
    for subset, ms in (("labelled", LABELLED), ("typical", TYPICAL), ("library", names)):
        ms = [m for m in ms if m in by and not by[m]["table"]["allowed"]]
        parts = []
        for g in G:
            own = "table" if g == "table" else "spline"
            w = min(ms, key=lambda m: by[m][g]["out"][own]["min_rod_criterion_mm"])
            wt = min(ms, key=lambda m: by[m][g]["out"]["table"]["min_rod_criterion_mm"])
            res[f"worst_rod_criterion_{subset}_{g}"] = {"model": [w, by[w][g]["out"][own]["min_rod_criterion_mm"]],
                                                       "table": [wt, by[wt][g]["out"]["table"]["min_rod_criterion_mm"]]}
            parts.append(f"{g} {by[wt][g]['out']['table']['min_rod_criterion_mm']:+.2f} ({wt})"
                         + ("" if g == "table" else f" / by the model {by[w][g]['out'][own]['min_rod_criterion_mm']:+.2f} ({w})"))
        lines.append(f"  worst rod criterion, {subset}, judged by the table: " + "; ".join(parts))
    lines.append("Expressiveness per move against the table: ticks modified (> 1 mm or 1 deg), velocity correlation, "
                 "y amplitude, held ticks")
    mod_t = [n for n in names if by[n]["table"]["out"]["ticks_modified"] and not by[n]["table"]["allowed"]]
    n_ticks = sum(by[n]["table"]["ticks"] for n in names)
    res["expressiveness"] = {}
    worst_names = []
    for g in G[1:]:
        changed = sorted((by[n][g]["out"]["vel_corr_mean"] - by[n]["table"]["out"]["vel_corr_mean"], n) for n in names
                         if by[n]["table"]["out"]["ticks_modified"] or by[n][g]["out"]["ticks_modified"])
        vc_t = float(np.mean([by[n]["table"]["out"]["vel_corr_mean"] for n in mod_t]))
        vc_g = float(np.mean([by[n][g]["out"]["vel_corr_mean"] for n in mod_t]))
        held = [sum(by[n][k]["out"]["classes"].get("held", 0) for n in names) for k in ("table", g)]
        res["expressiveness"][g] = {
            "mean_vel_corr_modified_moves": [vc_t, vc_g], "moves": len(mod_t),
            "ticks_modified_share": [sum(by[n][k]["out"]["ticks_modified"] for n in names) / n_ticks for k in ("table", g)],
            "held_ticks": held, "vel_corr_change_worst": changed[:8], "vel_corr_change_best": changed[-5:],
            "moves_losing_more_than_0.05": [n for d, n in changed if d < -0.05],
            "moves_gaining_more_than_0.05": [n for d, n in changed if d > 0.05]}
        e = res["expressiveness"][g]
        lines.append(f"  {g}: mean velocity correlation of the {len(mod_t)} moves the table modifies {vc_t:.3f} -> {vc_g:.3f} "
                     f"({vc_g - vc_t:+.3f}); ticks modified {100 * e['ticks_modified_share'][0]:.1f} -> "
                     f"{100 * e['ticks_modified_share'][1]:.1f} %; held ticks {held[0]} -> {held[1]}; losing > 0.05: "
                     f"{', '.join(f'{n} {d:+.2f}' for d, n in changed if d < -0.05) or 'none'}; gaining > 0.05: "
                     f"{', '.join(n for n in e['moves_gaining_more_than_0.05']) or 'none'}")
        worst_names += [n for d, n in changed[:5]]
    res["expressiveness"]["vel_corr_change_worst"] = [[0, n] for n in dict.fromkeys(worst_names)]
    for n in WATCH + [m for m in dict.fromkeys(worst_names) if m not in WATCH]:
        if n not in by:
            continue
        cells = []
        for g in G:
            o = by[n][g]["out"]
            cells.append(f"{100 * o['ticks_modified'] / by[n][g]['ticks']:3.0f}% {o['vel_corr_mean']:.3f} "
                         f"y {o['amplitude_ratio']['y']:.2f} held {o['classes'].get('held', 0)}")
        lines.append(f"  {n:18s} " + " | ".join(cells))
    lines.append("Cost (Python, this machine; not the native port): per tick of the gate, by class, ms p50 / p99 / max; "
                 "the rod test within it; rod-test calls per tick (p50)")
    res["cost"] = {}
    for g in G:
        per = [row for n in names for row in by[n][g]["cost"]["per_tick"]]
        cls = sorted({r[0] for r in per})
        res["cost"][g] = {
            c: {"n": sum(r[0] == c for r in per),
                "tick_ms": [float(np.percentile([r[1] * 1e3 for r in per if r[0] == c], q)) for q in (50, 99, 100)],
                "rod_ms": [float(np.percentile([r[2] * 1e3 for r in per if r[0] == c], q)) for q in (50, 99, 100)],
                "rod_calls_p50": float(np.median([r[3] for r in per if r[0] == c]))} for c in cls}
        gate = sum(by[n][g]["cost"]["gate_s"] for n in names)
        rod = sum(by[n][g]["cost"]["rod_s_gate"] for n in names)
        calls = sum(by[n][g]["cost"]["rod_calls_all"] for n in names)
        rod_all = sum(by[n][g]["cost"]["rod_s_all"] for n in names)
        res["cost"][g]["_share"] = {"gate_s": gate, "rod_s_gate": rod, "rod_share_gate": rod / gate,
                                    "rod_s_per_call_ms": 1e3 * rod_all / calls, "rod_calls": calls,
                                    "total_s": sum(by[n][g]["cost"]["total_s"] for n in names)}
    for c in sorted(k for k in res["cost"]["table"] if not k.startswith("_")):
        cells = []
        for g in G:
            x = res["cost"][g].get(c)
            if x:
                cells.append(f"{g} n {x['n']} tick {'/'.join(f'{v:.0f}' for v in x['tick_ms'])} rod "
                             f"{'/'.join(f'{v:.0f}' for v in x['rod_ms'])} ({x['rod_calls_p50']:.0f})")
        lines.append(f"  {c:9s} " + " | ".join(cells))
    lines.append("  rod test per call (ms) and share of the gate time: " + "; ".join(
        f"{g} {res['cost'][g]['_share']['rod_s_per_call_ms']:.2f} ms, {100 * res['cost'][g]['_share']['rod_share_gate']:.0f} %"
        for g in G) + " (Python: numpy call overhead dominates the model's cost; the native cost is not measured)")
    return res, lines


def part_control(names, offsets=(0.01, 0.25)):
    """The filter's own sensitivity: the table lowered by a small and by a model-sized constant, on the moves whose
    expressiveness changed most with the model."""
    keys = list(GEOMETRIES) + [f"table-{o:g}" for o in offsets]
    jobs = [(n, g) for n in names for g in keys]
    with ProcessPoolExecutor(JOBS) as ex:
        rows = list(ex.map(_filter_job, jobs))
    by = {}
    for r in rows:
        by.setdefault(r["move"], {})[r["geometry"]] = r
    lines = ["Control: the table lowered by a constant (a uniform margin, no shape change) on the moves that changed "
             "most; velocity correlation / ticks modified (> 1 mm or 1 deg) / held ticks"]
    res = {}
    for n in names:
        res[n] = {k: {"vel_corr": by[n][k]["out"]["vel_corr_mean"], "modified": by[n][k]["out"]["ticks_modified"],
                      "held": by[n][k]["out"]["classes"].get("held", 0),
                      "rod_criterion_own": by[n][k]["out"]["table"]["min_rod_criterion_mm"]} for k in keys}
        lines.append(f"  {n:18s} " + " | ".join(
            f"{k} {res[n][k]['vel_corr']:.3f} / {100 * res[n][k]['modified'] / by[n][k]['ticks']:.0f} % / {res[n][k]['held']}"
            for k in keys))
    return res, lines


# --------------------------------------------------------------------------------------------- runs
def _runs_job(path):
    """Per geometry, the per-rod centre-line distance series of a labelled run, predicted (rod tracking model of
    rod_recalibrate.py) and measured, at 100 Hz, with the approach speed: as rod_recalibrate.job."""
    import overshoot_model as om
    from reachy_collision.frames import world_to_body
    from reachy_collision.kinematics import Kinematics
    from reachy_collision.rod_lip import RodLip
    from rod_recalibrate import ROD_MODEL, series
    from v2_calibrate import _m

    kin = Kinematics(automatic_body_yaw=False)
    L = {g: RodLip(geometry=g) for g in GEOMETRIES}
    rows = [json.loads(line) for line in open(path)]
    ticks = [r["scheduled"] for r in rows if r["event"] == "tick"]
    run = om.load_run(path)
    q = om.TrackingModel.load(ROD_MODEL).predict(run["target"], 0.01, run["measured"][0])
    rec = np.array([s["received"] for s in run["states"]])
    tl = np.interp(run["t"], run["state_t"], rec)
    idx = np.clip(np.searchsorted(run["state_t"], run["t"], side="right") - 1, 0, len(run["states"]) - 1)
    pt, pc, mt, mc = [], {g: [] for g in GEOMETRIES}, [], {g: [] for g in GEOMETRIES}
    prev = None
    for i in np.where((tl >= ticks[0]) & (tl <= ticks[-1] + 0.3))[0]:
        s = run["states"][idx[i]]["measured"]
        seed = world_to_body(_m(s["target_head_pose"]), s["target_body_yaw"])
        F = kin.fk(np.r_[0.0, q[i, 1:]], prev if prev is not None else seed)
        if np.all(np.isfinite(F)):
            r = {g: L[g].per_rod(F, q[i, 1:]) for g in GEOMETRIES}
            if all(v is not None for v in r.values()):
                pt.append(tl[i] - ticks[0])
                for g in GEOMETRIES:
                    pc[g].append(r[g][0])
                prev = F
    for r in rows:
        if r["event"] == "state" and ticks[0] <= r["received"] <= ticks[-1] + 0.3:
            m = r["measured"]
            T = world_to_body(_m(m["head_pose"]), m["body_yaw"])
            res = {g: L[g].per_rod(T, np.array(m["head_joints"][1:], float)) for g in GEOMETRIES}
            if all(v is not None for v in res.values()):
                mt.append(r["received"] - ticks[0])
                for g in GEOMETRIES:
                    mc[g].append(res[g][0])
    return os.path.basename(path)[:-6], {g: {"predicted": series(pt, pc[g]), "measured": series(mt, mc[g])}
                                         for g in GEOMETRIES}


def part_runs():
    if not (ROOT / "logs/ui").is_dir():
        return {"skipped": "logs/ui absent (robot logs, not published)"}, [
            "Labelled runs: skipped, logs/ui is not present on this machine (robot logs, not published). Rerun "
            "`python experiments/06_rods/lip_model_eval.py runs` where the logs are."]
    from reachy_collision.filter_v2 import (ROD_CONTACT_CAP_MM, ROD_CONTACT_STATIC_MM, ROD_CONTACT_TAU_S,
                                            ROD_CONTACT_VCAP_MM_S, FilterV2)
    from rod_recalibrate import HIT_RUNS, ROD_CLEAR, ROD_HIT, runs

    paths = runs(ROD_HIT + ROD_CLEAR + ("dance3",))
    with ProcessPoolExecutor(JOBS) as ex:
        data = dict(ex.map(_runs_job, paths))
    f = FilterV2()

    def contact_score(Cg, V):  # calibrated contact criterion (< 0: contact)
        need = ROD_CONTACT_STATIC_MM + np.minimum(ROD_CONTACT_TAU_S * np.maximum(V - ROD_CONTACT_VCAP_MM_S, 0.0),
                                                  ROD_CONTACT_CAP_MM)
        return float(np.min(Cg - need))

    def rule_score(Cg, V):  # the filter's per-rod rule, margin included (< 0: the filter would act)
        return float(np.min(Cg - f.rod_requirement(V) - f._rod["rod_margin_mm"]))

    res, lines = {"runs": {}}, ["Labelled runs (predicted rod poses as rod_recalibrate.py; measured poses): score = "
                                "min over time and rods of c - requirement (< 0: contact, or the rule acts), "
                                "table / spline / spline-local"]
    for g in GEOMETRIES:
        res[g] = {}
    for n, d in sorted(data.items()):
        mv = n.split("_", 1)[1].rsplit("_", 1)[0]
        hit = mv in ROD_HIT or n.endswith(HIT_RUNS)
        clear = mv in ROD_CLEAR
        lab = "hit" if hit else "clear" if clear else "unlabelled"
        row = {"label": lab}
        for g in GEOMETRIES:
            row[g] = {w: {"contact": contact_score(*d[g][w]), "rule": rule_score(*d[g][w])} for w in ("predicted", "measured")}
        res["runs"][n] = row
        lines.append(f"  {n:38s} {lab:10s} contact pred " + " / ".join(f"{row[g]['predicted']['contact']:+.2f}" for g in GEOMETRIES)
                     + ", rule pred " + " / ".join(f"{row[g]['predicted']['rule']:+.2f}" for g in GEOMETRIES)
                     + ", contact meas " + " / ".join(f"{row[g]['measured']['contact']:+.2f}" for g in GEOMETRIES))
    for g in GEOMETRIES:
        for w in ("predicted", "measured"):
            for k in ("contact", "rule"):
                hits = [r[g][w][k] for r in res["runs"].values() if r["label"] == "hit"]
                clears = [r[g][w][k] for r in res["runs"].values() if r["label"] == "clear"]
                res[g][f"{w}_{k}"] = {"hits_as_hits": int(sum(h < 0 for h in hits)), "hits": len(hits),
                                      "clears_as_clears": int(sum(c >= 0 for c in clears)), "clears": len(clears),
                                      "closest_hit": float(max(hits)), "closest_clear": float(min(clears)),
                                      "separation": float(min(clears) - max(hits))}
    for w in ("predicted", "measured"):
        for k in ("contact", "rule"):
            cells = [f"{g}: hits as hits {res[g][f'{w}_{k}']['hits_as_hits']}/{res[g][f'{w}_{k}']['hits']}, no-hits "
                     f"clear {res[g][f'{w}_{k}']['clears_as_clears']}/{res[g][f'{w}_{k}']['clears']}, separation "
                     f"{res[g][f'{w}_{k}']['separation']:+.2f} mm" for g in GEOMETRIES]
            lines.append(f"  {w} poses, {k}: " + "; ".join(cells))
    return res, lines


# ----------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("parts", nargs="*", default=["fit", "cascade", "filter", "runs"])
    ap.add_argument("--quick", action="store_true", help="a few moves only (no results written)")
    a = ap.parse_args()
    path_j, path_t = OUT / "lip_model_eval.json", OUT / "lip_model_eval.txt"
    res = json.loads(path_j.read_text()) if path_j.exists() and not a.quick else {}
    txt = {}
    if path_t.exists() and not a.quick:
        cur = None
        for line in path_t.read_text().splitlines():
            if line.startswith("## "):
                cur = line[3:]
                txt[cur] = []
            elif cur:
                txt[cur].append(line)
    for part in a.parts:
        t0 = time.time()
        if part == "fit":
            r, lines = part_fit()
        elif part == "cascade":
            r, lines = part_cascade(a.quick)
        elif part == "filter":
            r, lines = part_filter(["side_to_side_sway", "dance2", "curious1", "yes1"] if a.quick else None)
        elif part == "control":
            prev = res.get("filter", {}).get("expressiveness", {}).get("vel_corr_change_worst", [])
            names = [n for _, n in prev][:8] or ["boredom2", "jackson_square", "reprimand2", "calming1", "go_away1",
                                                 "dying1"]
            r, lines = part_control(names)
        elif part == "runs":
            r, lines = part_runs()
        else:
            raise SystemExit(f"unknown part {part}")
        r["seconds"] = time.time() - t0
        res[part] = r
        txt[part] = lines
        print(f"## {part} ({r['seconds']:.0f} s)\n" + "\n".join(lines), flush=True)
    if not a.quick:
        OUT.mkdir(parents=True, exist_ok=True)
        path_j.write_text(json.dumps(res, indent=1, default=float) + "\n")
        order = [p for p in ("fit", "cascade", "filter", "control", "runs") if p in txt]
        path_t.write_text("\n".join(f"## {p}\n" + "\n".join(txt[p]) for p in order) + "\n")


if __name__ == "__main__":
    main()
