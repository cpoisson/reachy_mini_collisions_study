"""Stewart rods and horns: clearances on the labelled runs, today's live runs and the whole library.

Offline only. See docs/stewart_rods.md. Writes experiments/06_rods/results/stewart_rods.json and prints a summary.

Datasets:
* ``labelled``: data/played_2026-12-16 (13 runs), measured poses with measured joints, and commanded
  targets with the daemon's IK joints (target_head_joints);
* ``live``: logs/ui/*_{off,on}.jsonl of the moves played on 2026-12-17 (measured and target, from the
  logged daemon state), plus the clearances at the IMU / microphone peaks of experiments/06_rods/results/shocks.json;
* ``library``: every emotion and dance target through the daemon's IK, original and filtered with the
  live UI's simple-page settings (pollen-coarse, 8 mm).

Usage: PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/06_rods/rods_eval.py [--jobs 10] [--skip-library]
"""

from __future__ import annotations

import argparse
import glob
import json
import math
import os
from concurrent.futures import ProcessPoolExecutor

import numpy as np

KEYS = ["rod_shell", "horn_shell", "rod_rod", "rod_horn", "horn_horn", "rod_head", "horn_head", "horn_fixed", "stop_deg"]
LIVE_MOVES = ["headbanger_combo", "dying1", "dance2", "irritated2", "side_peekaboo", "lonely1", "curious1", "yes1",
              "fear1", "scared1"]

_S = None  # per-process scene


def _scene():
    global _S
    if _S is None:
        from reachy_collision import Envelope
        from rods_scene import Scene

        _S = Scene()
        _S._horn_setup()
        _S.qs, _S.tab = _S.horn_angle_table(0.25)
        _S.env = Envelope("rim60")
        from reachy_collision.kinematics import Kinematics

        _S.kin = Kinematics()
    return _S


def horn_fixed(S, joints6):
    """Horn vs fixed parts other than its own motor (exact meshes), from the per-angle table."""
    best = (math.inf, "")
    for i, q in enumerate(joints6):
        d = float(np.interp(q, S.qs, S.tab[i, 1]))
        if d < best[0]:
            best = (d, f"horn{i + 1}-fixed")
    return best


def eval_frames(job):
    """job = (tag, [(t, T_body 4x4, joints6)]) -> per-frame rows."""
    from reachy_collision.kinematics import JOINT_LIMITS

    tag, frames = job
    S = _scene()
    rows = []
    for t, Tb, raw in frames:
        Tb, raw = np.asarray(Tb, float), np.asarray(raw, float)
        if not np.all(np.isfinite(Tb)):
            continue
        # Rods and horns from the IK of the pose (self-consistent: the logged pose and joints are not
        # sampled at the same instant, up to several mm apart on fast moves). The horn-vs-fixed check only
        # depends on each motor angle, so it uses the logged joints when there are any.
        j = S.kin.ik(Tb, 0.0)[1:]
        if not np.all(np.isfinite(j)):
            continue
        f = S.frame(Tb, j)
        f["closure_raw_mm"] = S.rods.closure_error_mm(Tb, raw) if np.all(np.isfinite(raw)) else float("nan")
        jj = raw if np.all(np.isfinite(raw)) else j
        f["horn_fixed"] = horn_fixed(S, jj)
        lo, hi = np.rad2deg(jj - JOINT_LIMITS[1:, 0]), np.rad2deg(JOINT_LIMITS[1:, 1] - jj)
        k = int(np.argmin(np.minimum(lo, hi)))
        f["stop_deg"] = (float(min(lo[k], hi[k])), f"stewart_{k + 1} {'lower' if lo[k] < hi[k] else 'upper'}")
        f["head_shell"] = (S.env.clearance_body(Tb, witness=False), "head-rim60")
        f["t"] = t
        rows.append(f)
    return tag, rows


def summarise(rows):
    out = {}
    for k in KEYS + ["head_shell"]:
        if not rows:
            continue
        i = int(np.argmin([r[k][0] for r in rows]))
        out[k] = dict(mm=round(rows[i][k][0], 2), pair=rows[i][k][1], t=round(rows[i]["t"], 3),
                      head_shell_mm=round(rows[i]["head_shell"][0], 2))
    out["frames"] = len(rows)
    for k, th in (("rod_shell", 1.0), ("rod_shell", 3.0), ("rod_rod", 2.0), ("horn_fixed", 0.3)):
        out[f"n_{k}_lt{th:g}"] = int(sum(r[k][0] < th for r in rows))
    out["n_rod_shell_lt1_head_ge8"] = int(sum(r["rod_shell"][0] < 1.0 and r["head_shell"][0] >= 8.0 for r in rows))
    out["closure_mm_max"] = round(max((r["closure_mm"] for r in rows), default=float("nan")), 4)
    raw = [r["closure_raw_mm"] for r in rows if np.isfinite(r["closure_raw_mm"])]
    out["closure_raw_mm_p50_max"] = [round(float(np.median(raw)), 2), round(float(max(raw)), 2)] if raw else None
    return out


# ------------------------------------------------------------------------------------------- loaders
def labelled_jobs(run_dir="data/played_2026-12-16"):
    from reachy_collision.frames import pose_from_xyzrpy, world_to_body
    from reachy_collision.moves import target_body_yaw

    jobs = []
    for f in sorted(glob.glob(os.path.join(run_dir, "*.json"))):
        name = os.path.basename(f)[:-5]
        fr = json.load(open(f))
        P = lambda p: pose_from_xyzrpy(*[p[k] for k in ("x", "y", "z", "roll", "pitch", "yaw")])  # noqa: E731
        meas = [(d["t"] - fr[0]["t"], world_to_body(P(d["head_pose"]), d["body_yaw"]), d["head_joints"][1:])
                for d in fr if d.get("head_pose") and d.get("head_joints")]
        targ = [(d["t"] - fr[0]["t"], world_to_body(P(d["target_head_pose"]), target_body_yaw(d)), d["target_head_joints"][1:])
                for d in fr if d.get("target_head_pose") and d.get("target_head_joints")]
        jobs += [(("labelled", name, "measured"), meas), (("labelled", name, "target"), targ)]
    return jobs


def _m(x):
    return np.array(x["m"], float).reshape(4, 4) if isinstance(x, dict) and "m" in x else None


def live_jobs(log_dir="logs/ui"):
    from reachy_collision.frames import world_to_body

    jobs = []
    for f in sorted(glob.glob(os.path.join(log_dir, "*.jsonl"))):
        base = os.path.basename(f)[:-6]
        move, mode = base[16:].rsplit("_", 1) if base.endswith(("_on", "_off")) else (None, None)
        if move not in LIVE_MOVES:
            continue
        rows = [json.loads(l) for l in open(f)]
        st = [r for r in rows if r.get("event") == "state" and r.get("measured")]
        meas, targ = [], []
        for r in st:
            m = r["measured"]
            H, J = _m(m.get("head_pose")), m.get("head_joints")
            if H is not None and J:
                meas.append((r["wall_s"], world_to_body(H, m["body_yaw"]), J[1:]))
            HT, JT = _m(m.get("target_head_pose")), m.get("target_head_joints")
            if HT is not None and JT:
                targ.append((r["wall_s"], world_to_body(HT, JT[0]), JT[1:]))
        settings = next((r for r in rows if r.get("event") == "settings"), {})
        jobs += [(("live", base, "measured", settings.get("geometry"), settings.get("margin_mm")), meas),
                 (("live", base, "target", settings.get("geometry"), settings.get("margin_mm")), targ)]
    return jobs


def library_jobs(filtered=True, chunk=400):
    from demo.live_core import run_filter
    from reachy_collision.frames import world_to_body
    from reachy_collision.kinematics import Kinematics
    from reachy_collision.moves import dance_names, emotion_names, load_move

    K = Kinematics()
    jobs, changed = [], {}
    names = [f"emo:{n}" for n in emotion_names()] + [f"dance:{n}" for n in dance_names()]
    for name in names:
        tr = load_move(name)
        variants = [("original", list(tr.head), list(tr.body_yaw), None)]
        if filtered:
            poses, yaws, mod, _, _ = run_filter(tr, "pollen-coarse", 8.0)
            variants.append(("filtered", poses, yaws, mod))
        for var, heads, yaws, mod in variants:
            fr = []
            for k, (H, by) in enumerate(zip(heads, yaws)):
                j = K.ik(np.asarray(H, float), float(by))  # daemon IK with automatic body yaw
                fr.append((float(tr.t[k]), world_to_body(np.asarray(H, float), j[0]) if np.isfinite(j[0]) else np.full((4, 4), np.nan), j[1:]))
            if mod is not None:
                changed[name] = [bool(x) for x in mod]
            for c0 in range(0, len(fr), chunk):
                jobs.append((("library", name, var, c0), fr[c0:c0 + chunk]))
    return jobs, changed


def envelope_stats(margin_mm=3.0):
    """reachy_collision.Envelope("rim60") with and without rods: labelled runs (measured) and the share of
    library target frames below the margin. Also the Python cost per check."""
    import time

    from reachy_collision import Envelope
    from reachy_collision.frames import world_to_body
    from reachy_collision.kinematics import Kinematics
    from reachy_collision.moves import LABELS, dance_names, emotion_names, load_move

    E = {False: Envelope("rim60"), True: Envelope("rim60", rods=True)}
    out = {"labelled_measured": {}, "library": {}}
    for (_, name, var), frames in labelled_jobs():
        if var != "measured":
            continue
        r = {}
        for rods, e in E.items():
            cs = [e.clearance_body(np.asarray(Tb, float)) for _, Tb, _ in frames]
            k = int(np.argmin([c.signed_mm for c in cs]))
            r["rods" if rods else "head"] = dict(mm=round(cs[k].signed_mm, 2), pair=cs[k].pair, piece=cs[k].piece)
        r["label"] = LABELS[name]
        out["labelled_measured"][name] = r
    K = Kinematics()
    Ts = []
    for name in [f"emo:{n}" for n in emotion_names()] + [f"dance:{n}" for n in dance_names()]:
        tr = load_move(name)
        for H, by in zip(tr.head, tr.body_yaw):
            j = K.ik(H, float(by))
            if np.isfinite(j[0]):
                Ts.append(world_to_body(H, j[0]))
    for rods, e in E.items():
        t, d, pairs = [], [], {}
        for Tb in Ts:
            t0 = time.perf_counter()
            c = e.clearance_body(Tb)
            t.append(time.perf_counter() - t0)
            d.append(c.signed_mm)
            if c.signed_mm < margin_mm:
                pairs[c.pair] = pairs.get(c.pair, 0) + 1
        d, t = np.array(d), np.array(t) * 1e6
        out["library"]["rods" if rods else "head"] = dict(
            frames=len(d), below_margin=int((d < margin_mm).sum()), share=round(float((d < margin_mm).mean()), 4),
            by_pair=pairs, us_median=round(float(np.median(t)), 1), us_p99=round(float(np.percentile(t, 99)), 1))
    out["margin_mm"] = margin_mm
    return out


# ---------------------------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=os.cpu_count())
    ap.add_argument("--skip-library", action="store_true")
    ap.add_argument("--out", default="experiments/06_rods/results/stewart_rods.json")
    ap.add_argument("--envelope-only", action="store_true", help="only the Envelope(rods=True) comparison")
    ap.add_argument("--report-only", action="store_true", help="rewrite experiments/06_rods/results/stewart_rods.txt from the JSON")
    a = ap.parse_args()
    if a.report_only:
        report(json.load(open(a.out)))
        return
    if a.envelope_only:
        out = json.load(open(a.out))
        out["envelope"] = envelope_stats()
        json.dump(out, open(a.out, "w"), indent=1)
        report(out)
        return

    jobs = labelled_jobs() + live_jobs()
    changed = {}
    if not a.skip_library:
        lj, changed = library_jobs()
        jobs += lj
    with ProcessPoolExecutor(a.jobs) as ex:
        res = list(ex.map(eval_frames, jobs, chunksize=1))

    out = {"labelled": {}, "live": {}, "library": {}, "near": {}}
    lib_rows = {}
    for tag, rows in res:
        if tag[0] == "library":
            lib_rows.setdefault((tag[1], tag[2]), []).extend((tag[3], r) for r in rows)
            continue
        key = f"{tag[1]}|{tag[2]}"
        s = summarise(rows)
        if tag[0] == "live":
            s["geometry"], s["margin_mm"] = tag[3], tag[4]
            s["_rows"] = rows  # kept for the shock peaks, removed before writing
        out[tag[0]][key] = s
    # library: per move and variant, plus frames the filter left unchanged
    for (name, var), items in lib_rows.items():
        rows = [r for _, r in sorted(items, key=lambda x: x[1]["t"])]
        s = summarise(rows)
        if var == "filtered" and name in changed:
            mod = changed[name]
            idx = [int(round(r["t"] / 0.02)) for r in rows]  # library moves are sampled at 50 Hz from t = 0
            un = [r for r, i in zip(rows, idx) if i < len(mod) and not mod[i]]
            s["unchanged"] = summarise(un)
        out["library"][f"{name}|{var}"] = s

    # shocks: rod/horn clearance within +-0.15 s of the IMU and microphone peaks
    shocks = json.load(open("experiments/06_rods/results/shocks.json")) if os.path.exists("experiments/06_rods/results/shocks.json") else []
    out["shocks"] = []
    for sh in shocks:
        part = "on" if sh["part"] == "filtered" else "off"
        cands = [v for k, v in out["live"].items() if k.split("|")[0][16:] == f"{sh['move']}_{part}" and k.endswith("|measured")]
        for peak in ("imu_peak_t", "mic_peak_t"):
            tp = sh.get(peak)
            best = None
            for c in cands:
                near = [r for r in c["_rows"] if abs(r["t"] - tp) <= 0.15]
                if near:
                    best = {k: round(min(r[k][0] for r in near), 2) for k in KEYS + ["head_shell"]}
            out["shocks"].append(dict(move=sh["move"], part=sh["part"], peak=peak, clearances=best))
    for v in out["live"].values():
        v.pop("_rows", None)

    out["envelope"] = envelope_stats()
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    json.dump(out, open(a.out, "w"), indent=1)
    report(out)


def report(out, path="experiments/06_rods/results/stewart_rods.txt"):
    """Plain-text summary (also written to ``path``)."""
    cols = ["rod_shell", "rod_rod", "rod_horn", "rod_head", "horn_shell", "horn_fixed", "stop_deg", "head_shell"]
    L = ["Stewart rods and horns: minimum clearance per run [mm] (stop_deg: degrees from the nearest URDF joint limit,",
         "negative = past it). Rods from the IK of the pose; horn_fixed from the logged joints. rod_rod uses 6 mm socket",
         "spheres (conservative). head_shell = rim60 on the same frames. Negative rod/horn values mean overlap.",
         "n<1: frames with rod_shell < 1 mm; of which head_shell >= 8 mm (the head-shell filter leaves them alone).", ""]

    def row(k, s):
        rs = s["rod_shell"]
        return (f"{k[:44]:44s}" + "".join(f"{s[c]['mm']:8.1f}" for c in cols)
                + f"  {rs['pair']} @head {rs['head_shell_mm']:.1f} | rod_rod {s['rod_rod']['pair']} | stop {s['stop_deg']['pair']}"
                + f" | n<1 {s['n_rod_shell_lt1']} ({s['n_rod_shell_lt1_head_ge8']}) | near stop {s['n_horn_fixed_lt0.3']}/{s['frames']}")

    hdr = f"{'':44s}" + "".join(f"{c[:8]:>8s}" for c in cols)
    for sec, filt in (("labelled", None), ("live", "|measured")):
        L += [f"== {sec}" + (" (measured)" if filt else ""), hdr]
        L += [row(k, s) for k, s in out[sec].items() if s.get("frames") and (filt is None or k.endswith(filt))]
        L.append("")
    lib = {k: v for k, v in out["library"].items() if v.get("frames")}
    L += ["== library, 20 lowest rod_shell (targets through the daemon IK; filtered = pollen-coarse 8 mm)", hdr]
    L += [row(k, s) for k, s in sorted(lib.items(), key=lambda kv: kv[1]["rod_shell"]["mm"])[:20]]
    orig = [s for k, s in lib.items() if k.endswith("|original")]
    filt = [s for k, s in lib.items() if k.endswith("|filtered")]
    un = [s["unchanged"] for s in filt if s.get("unchanged", {}).get("frames")]
    tot = lambda xs, key: sum(x[key] for x in xs)  # noqa: E731
    L += ["", f"library original: {len(orig)} moves, {tot(orig, 'frames')} frames; rod_shell < 1 mm on {tot(orig, 'n_rod_shell_lt1')} frames "
          f"({sum(s['n_rod_shell_lt1'] > 0 for s in orig)} moves), of which head_shell >= 8 mm: {tot(orig, 'n_rod_shell_lt1_head_ge8')}; "
          f"rod_rod < 2 mm: {tot(orig, 'n_rod_rod_lt2')}; horn within 0.3 mm of a fixed part: {tot(orig, 'n_horn_fixed_lt0.3')}",
          f"library filtered, frames the filter left unchanged: {tot(un, 'frames')}; rod_shell < 1 mm on {tot(un, 'n_rod_shell_lt1')} "
          f"({sum(s['n_rod_shell_lt1'] > 0 for s in un)} moves); horn within 0.3 mm of a fixed part: {tot(un, 'n_horn_fixed_lt0.3')}",
          f"min over everything: horn_shell {min(s['horn_shell']['mm'] for s in lib.values()):.1f}, "
          f"rod_head {min(s['rod_head']['mm'] for s in lib.values()):.1f}, rod_horn {min(s['rod_horn']['mm'] for s in lib.values()):.1f}", ""]
    L.append("== at the IMU / microphone peaks (experiments/06_rods/results/shocks.json), min within +-0.15 s")
    for s in out["shocks"]:
        c = s["clearances"] or {}
        L.append(f"{s['move']:14s} {s['part']:9s} {s['peak']:10s} " + " ".join(f"{k} {c[k]:.1f}" for k in cols if k in c))
    if "envelope" in out:
        e = out["envelope"]
        L += ["", f"== Envelope('rim60') vs Envelope('rim60', rods=True), margin {e['margin_mm']} mm",
              "labelled (measured): " + "; ".join(f"{n} [{v['label']}] {v['head']['mm']:.1f} -> {v['rods']['mm']:.1f} ({v['rods']['pair']})"
                                                for n, v in e["labelled_measured"].items())]
        for k, v in e["library"].items():
            L.append(f"library {k}: {v['below_margin']}/{v['frames']} frames below the margin ({100 * v['share']:.1f} %), "
                     f"by pair {v['by_pair']}, Python check {v['us_median']} us median / {v['us_p99']} us p99 (Mac)")
    text = "\n".join(L) + "\n"
    open(path, "w").write(text)
    print(text)


if __name__ == "__main__":
    main()
