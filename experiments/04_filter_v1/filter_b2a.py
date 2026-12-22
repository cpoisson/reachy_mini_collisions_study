"""Offline evaluation of the reference filter (B2a) on the 13 recorded runs, headbanger_combo, helpful1
and the full emotions + dances library, at one margin.

Usage: HF_HUB_OFFLINE=1 python filter_b2a.py --margin 5   (and --margin 8; --geometry rim60 --margin 3)
Writes experiments/04_filter_v1/results/filter_b2a_m<margin>.txt and .json (experiments/04_filter_v1/results/filter_b2a_<profile>_m<margin>.* for other profiles).
"""

from __future__ import annotations

import argparse
import json
import math
import time

import numpy as np

from reachy_collision import Envelope
from reachy_collision.filter import CLASSES, FilterConfig, move_allowlist
from reachy_collision.frames import interpolate, pose_delta, world_to_body
from reachy_collision.kinematics import Kinematics
from reachy_collision.moves import (KNOWN_HITS, LABELS, dance_names, emotion_names, load_dance, load_emotion,
                                    load_recorded_run, sdk_sleep_trajectory)
from reachy_collision.offline import _dev, metrics, run

ap = argparse.ArgumentParser()
ap.add_argument("--margin", type=float, default=5.0)
ap.add_argument("--quick", action="store_true", help="skip the full library")
ap.add_argument("--geometry", default="pollen-coarse", help="geometry profile (pollen-coarse, rim60, or a manifest path)")
a = ap.parse_args()

env = Envelope(a.geometry)
kin = Kinematics()
cfg = FilterConfig(margin_mm=a.margin)
lines: list[str] = []


def say(s=""):
    print(s)
    lines.append(s)


def fmt_row(m):
    c = m["classes"]
    return (f"{m['name']:24s} {m['ticks']:5d} {m['modified']:5d} {100*m['modified_share']:5.1f}% "
            f"{m['dev_mm']['mean']:5.1f} {m['dev_mm']['p99']:5.1f} {m['dev_mm']['max']:5.1f} "
            f"{m['dev_deg']['mean']:5.1f} {m['dev_deg']['p99']:5.1f} {m['dev_deg']['max']:5.1f} "
            f"{m['min_request_clearance_mm']:7.1f} {m['min_slack_mm']:6.2f} {m['min_segment_clearance_mm']:6.2f} "
            f"{m['max_release_s']:5.2f} {m['limit_clamped']:4d} {m['unreachable']:4d} {m['rate_limited']:4d} "
            + " ".join(f"{c[k]:4d}" for k in CLASSES))


HEAD = (f"{'move':24s} {'ticks':>5s} {'mod':>5s} {'mod%':>6s} {'dmm':>5s} {'p99':>5s} {'max':>5s} "
        f"{'ddeg':>5s} {'p99':>5s} {'max':>5s} {'minreq':>7s} {'minS':>6s} {'minSeg':>6s} {'rel_s':>5s} "
        f"{'clmp':>4s} {'unr':>4s} {'rlim':>4s} " + " ".join(f"{k[:4]:>4s}" for k in CLASSES))

pin = env.pin
say(f"Reference filter B2a, margin {a.margin:g} mm, geometry {pin['profile']} sha256 {pin['sha256'][:16]}..., "
    f"reachy_mini {pin['reachy_mini']}, kinematics {kin.source} (automatic body yaw)")
say(f"output speed per tick <= max(request speed, release floor {cfg.release_mm_s:g} mm/s, {cfg.release_deg_s:g} deg/s, "
    f"x{cfg.release_min_scale:g} at the margin), absolute caps {cfg.max_speed_mm_s:g} mm/s, {cfg.max_speed_deg_s:g} deg/s, "
    f"body yaw {cfg.max_body_yaw_deg_s:g} deg/s; segment step {cfg.seg_step_mm:g} mm, "
    f"max {cfg.seg_max_samples} samples; projection {cfg.grad_iters} gradient steps (+{cfg.grad_overshoot_mm:g} mm), "
    f"{cfg.bisect_iters} bisections")
say("Columns: ticks, modified ticks (incl. rate limiting and release), deviation from the (joint-saturated) request mean/p99/max in mm and deg, "
    "min request clearance, min output slack, min segment clearance (sampled), longest release [s], "
    "ticks clamped at joint limits, unreachable requests (the previous request is kept, as the daemon does), "
    "ticks shortened by the rate limits, ticks per class.")

out = dict(margin_mm=a.margin, geometry=pin, config={k: v for k, v in cfg.__dict__.items() if not callable(v)},
           kinematics=kin.source, runs={}, focus={}, library={}, allowlist={}, pooled={}, cost_us={})
allcost = {c: [] for c in CLASSES}
pooled_dev = {}


def do(group, traj, tag=None, allow=None):
    c = cfg if allow is None else FilterConfig(**{**cfg.__dict__, "allowlist": allow})
    f, res = run(traj, c, env, kin, tag=tag)
    m = metrics(f, traj, res)
    for k, v in m["cost_us"].items():
        allcost[k] += v
    R = [r for r in res if r is not None]
    pooled_dev[(group, traj.name)] = (np.array([_dev(r.pose, r.request_reachable, r.body_yaw_resolved) for r in R]),
                                      np.array([r.modified for r in R]))
    m.pop("cost_us")
    return f, res, m


# ---------------------------------------------------------------- 13 recorded runs (commanded targets)
say("\n== 13 recorded runs: commanded targets, body yaw from target_head_joints[0], recorded rate (~25 Hz)")
say(HEAD)
path_err = []
for n in LABELS:
    tr = load_recorded_run(n)
    f, res, m = do("runs", tr)
    m["label"] = LABELS[n]
    out["runs"][n] = m
    say(fmt_row(m) + f"   [{LABELS[n]}]")
    # joint-space path vs pose-space path between consecutive outputs (midpoint)
    R = [r for r in res if r is not None]
    for p, q in zip(R[:-1], R[1:]):
        if not (np.all(np.isfinite(p.joints)) and np.all(np.isfinite(q.joints))):
            continue
        Fm = kin.fk(0.5 * (p.joints + q.joints), p.pose, iters=10)
        Pm = interpolate(world_to_body(p.pose, p.body_yaw_resolved), world_to_body(q.pose, q.body_yaw_resolved), 0.5)
        Jm = world_to_body(Fm, 0.5 * (p.joints[0] + q.joints[0]))
        dl, da = pose_delta(Pm, Jm)
        path_err.append((dl * 1e3, math.degrees(da), env.clearance_body(Jm, witness=False) - env.clearance_body(Pm, witness=False)))
pe = np.array(path_err)
say(f"joint-space vs pose-space path, midpoint of each output segment ({len(pe)} segments): "
    f"translation p99 {np.percentile(pe[:,0],99):.2f} max {pe[:,0].max():.2f} mm; rotation p99 {np.percentile(pe[:,1],99):.2f} "
    f"max {pe[:,1].max():.2f} deg; clearance difference min {pe[:,2].min():.2f} mm")
out["path_check"] = dict(segments=int(len(pe)), trans_p99_mm=float(np.percentile(pe[:, 0], 99)), trans_max_mm=float(pe[:, 0].max()),
                         rot_p99_deg=float(np.percentile(pe[:, 1], 99)), rot_max_deg=float(pe[:, 1].max()),
                         clearance_diff_min_mm=float(pe[:, 2].min()))
hits = [m for m in out["runs"].values() if m["label"] != "no hit"]
nos = [m for m in out["runs"].values() if m["label"] == "no hit"]
say(f"hits: min output slack {min(m['min_slack_mm'] for m in hits):.2f} mm, min segment clearance "
    f"{min(m['min_segment_clearance_mm'] for m in hits):.2f} mm; "
    f"moves below the margin on the output: {[m['name'] for m in hits if m['min_clearance_mm'] < a.margin - 1e-6]}")

# ---------------------------------------------------------------- focus moves (dataset targets, 50 Hz)
say("\n== focus moves (dataset targets, 50 Hz)")
say(HEAD)
for name, loader in (("headbanger_combo", load_dance), ("helpful1", load_emotion)):
    tr = loader(name)
    _, _, m = do("focus", tr)
    out["focus"][name] = m
    say(fmt_row(m))

# ---------------------------------------------------------------- full library
if not a.quick:
    say("\n== full library (all emotions at 50 Hz, all dances 4 cycles at 50 Hz)")
    say(HEAD)
    t0 = time.time()
    names = [("emotions", n) for n in emotion_names()] + [("dances", n) for n in dance_names()]
    for src, n in names:
        try:
            tr = load_emotion(n) if src == "emotions" else load_dance(n)
        except (KeyError, ValueError) as e:  # files without set_target_data
            say(f"{n:24s} skipped ({e!r})")
            continue
        _, _, m = do("library", tr)
        out["library"][f"{src}:{n}"] = m
        say(fmt_row(m))
    say(f"library: {len(out['library'])} moves in {time.time()-t0:.0f} s")

# ---------------------------------------------------------------- known-safe retract poses
say("\n== known-safe retract poses (Pollen's design) with the coarse geometry, without and with the allowlist hook")
retract = [("mini-deep-sleep", lambda: load_emotion("mini-deep-sleep")), ("waiting", lambda: load_emotion("waiting")),
           ("toc-toc-toc", lambda: load_emotion("toc-toc-toc")), ("sleep", sdk_sleep_trajectory)]
for n, ld in retract:
    try:
        tr = ld()
    except Exception as e:  # noqa: BLE001
        say(f"{n}: not available ({e!r})")
        continue
    _, _, m0 = do("retract", tr, tag=n)
    _, _, m1 = do("retract-allow", tr, tag=n, allow=move_allowlist())
    out["allowlist"][n] = dict(without=m0, with_allowlist=m1)
    say(f"{n:16s} min request clearance {m0['min_request_clearance_mm']:6.1f} mm; ticks below the margin "
        f"{m0['request_below_margin']}/{m0['ticks']}; without allowlist: "
        f"modified {m0['modified']} ticks, max deviation {m0['dev_mm']['max']:.1f} mm / {m0['dev_deg']['max']:.1f} deg; "
        f"with allowlist: modified {m1['modified']}, max deviation {m1['dev_mm']['max']:.1f} mm / {m1['dev_deg']['max']:.1f} deg")

# ---------------------------------------------------------------- pooled
say("\n== pooled")


def pool(keys, label):
    D = [pooled_dev[k] for k in keys if k in pooled_dev]
    if not D:
        return None
    dev = np.concatenate([d for d, _ in D])
    mod = np.concatenate([m for _, m in D])
    r = dict(ticks=int(len(mod)), modified_share=float(mod.mean()), dev_mm_p99=float(np.percentile(dev[:, 0], 99)),
             dev_deg_p99=float(np.percentile(dev[:, 1], 99)), dev_mm_max=float(dev[:, 0].max()),
             dev_deg_max=float(dev[:, 1].max()))
    say(f"{label:44s} ticks {r['ticks']:6d}  modified {100*r['modified_share']:5.2f}%  deviation p99 "
        f"{r['dev_mm_p99']:.2f} mm / {r['dev_deg_p99']:.2f} deg, max {r['dev_mm_max']:.1f} mm / {r['dev_deg_max']:.1f} deg")
    return r


out["pooled"]["runs_no_hit"] = pool([("runs", m["name"]) for m in nos], "recorded no-hit runs (targets)")
out["pooled"]["runs_hit"] = pool([("runs", m["name"]) for m in hits], "recorded hit runs (targets)")
if out["library"]:
    lib_keys = [("library", m["name"]) for m in out["library"].values()]
    out["pooled"]["library"] = pool(lib_keys, "library, all moves")
    out["pooled"]["library_outside_hits"] = pool([k for k in lib_keys if k[1] not in KNOWN_HITS],
                                                 "library outside the 6 observed hits")
    out["pooled"]["library_no_hit_labelled"] = pool([k for k in lib_keys if LABELS.get(k[1]) == "no hit"],
                                                    "library, the 7 confirmed no-hit moves")
    out["pooled"]["library_no_hit_except_waiting"] = pool(
        [k for k in lib_keys if LABELS.get(k[1]) == "no hit" and k[1] != "waiting"],
        "library, confirmed no-hit moves except waiting")
    touched = [m["name"] for m in out["library"].values() if m["modified"] > 0]
    say(f"library moves touched: {len(touched)}/{len(out['library'])}")
    out["pooled"]["library_touched"] = touched

allm = list(out["runs"].values()) + list(out["focus"].values()) + list(out["library"].values())
vr = max(m["speed_ratio"]["translation"] for m in allm), max(m["speed_ratio"]["rotation"] for m in allm)
ve = max(m["speed_excess"]["mm"] for m in allm), max(m["speed_excess"]["deg"] for m in allm)
out["pooled"]["speed"] = dict(max_ratio_translation=vr[0], max_ratio_rotation=vr[1], max_excess_mm=ve[0], max_excess_deg=ve[1])
say(f"output speed vs request: max (output max / max(request max, release floor)) {vr[0]:.3f} translation, {vr[1]:.3f} rotation; "
    f"worst per-tick excess over max(request step, release floor) {ve[0]:.2g} mm, {ve[1]:.2g} deg")

say("\n== per-tick cost by class (Mac, Python, includes IK, FK check, clearance, segment check) [us]")
for c in CLASSES:
    v = np.array(allcost[c])
    if len(v):
        out["cost_us"][c] = dict(n=int(len(v)), p50=float(np.percentile(v, 50)), p99=float(np.percentile(v, 99)),
                                 max=float(v.max()))
        say(f"{c:12s} n {len(v):6d}  p50 {np.percentile(v,50):7.0f}  p99 {np.percentile(v,99):7.0f}  max {v.max():7.0f}")

tag = f"m{a.margin:g}" if a.geometry == "pollen-coarse" else f"{env.pin['profile']}_m{a.margin:g}"
open(f"experiments/04_filter_v1/results/filter_b2a_{tag}.txt", "w").write("\n".join(lines) + "\n")
json.dump(out, open(f"experiments/04_filter_v1/results/filter_b2a_{tag}.json", "w"), indent=1, default=float)
print(f"wrote experiments/04_filter_v1/results/filter_b2a_{tag}.txt/.json")
