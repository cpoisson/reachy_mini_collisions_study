"""Head margin from the approach speed (#42): calibration on the operator's labelled runs.

The head's regional biases of #30 were the predicted minimum of runs that touched fast, so they also stopped slow
approaches (side_peekaboo stopped about 15 mm short). Filter v2 now asks, on the predicted pose, per region of
the shell (azimuth of the head witness, body frame, 45-degree sectors blended over +-7.5 degrees):

    clearance >= head_static_mm[region] + min(head_cap_mm, head_tau_s[region] * (v - head_vfloor_mm_s)) + head_margin_mm

with v the approach speed of the head toward the shell: the largest closing speed of the predicted minimum head
clearance over the last head_window_s, counted only within HEAD_SPEED_BAND_MM of the shell (as the rods).

For every labelled 1x run (data/labels_operator_2026-12-17.jsonl, mapped to the logs below), the predicted pose of
the logged joint targets (coupled tracking model, experiments/03_lag_tracking/results/tracking_model.json), every 10 ms of playback: the head
pieces within reach of the minimum (clearance, witness azimuth) and the approach speed. A hit must violate the rule
(without the margin) somewhere, a no-hit must not anywhere. The search keeps the parameters with the widest label
margin (smallest distance of the worst run to the boundary), then reports every run.

    PYTHONPATH=. HF_HUB_OFFLINE=1 python experiments/05_filter_v2/head_rule_calibrate.py   # -> experiments/05_filter_v2/results/head_rule.{txt,json}
"""

from __future__ import annotations

import itertools
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments/03_lag_tracking"))

SECTORS = ("F", "FL", "L", "BL", "B", "BR", "R", "FR")
# Head contacts (operator labels; the region as reported, or where the run's prediction reaches its minimum).
HITS = {
    "20261217-201348_dance3_off": "heavy", "20261217-201559_dance3_off": "heavy",
    "20261217-201420_dance3_on": "contact", "20261217-201503_dance3_on": "contact", "20261217-201526_dance3_on": "contact",
    "20261218-000201_dance3_v2": "light (left cheek)",
    "20261217-201631_lonely1_off": "contact", "20261217-201654_lonely1_on": "light", "20261217-201737_lonely1_on": "light",
    "20261217-201808_fear1_off": "heavy", "20261217-201834_fear1_on": "heavy",
    "20261217-202040_headbanger_combo_off": "heavy", "20261217-202134_headbanger_combo_on": "light (clack)",
    "20261217-202215_irritated2_off": "contact", "20261217-202237_irritated2_on": "light",
    "20261217-202337_dying1_off": "heavy", "20261217-202405_dying1_on": "light",
    "20261217-225046_dying1_opt": "very small", "20261217-225104_dying1_opt": "very small",
    "20261217-225155_dying1_opt": "very small",
    "20261217-202502_scared1_off": "contact", "20261217-201908_side_peekaboo_off": "light",
    "20261217-202620_helpful1_off": "contact", "20261217-202658_helpful1_on": "light (clack)",
    "20261217-202707_helpful1_on": "light (clack)",
    "20261217-223124_helpful1_v2": "light", "20261217-223258_helpful1_v2": "light",
    "20261217-223321_helpful1_v2": "light", "20261217-223327_helpful1_v2": "light",
    "20261217-223352_helpful1_v2": "light", "20261217-223412_helpful1_v2": "light",
    "20261217-201228_dance2_off": "shell + rod", "20261217-201308_dance2_on": "very light",
}
# Head no-hits: the slow approaches of the task first, then the fast moves that no longer touched.
NO_HITS = {
    "20261217-201941_side_peekaboo_on": "slow", "20261218-130834_side_peekaboo_v2": "slow",
    "20261217-202527_scared1_on": "", "20261217-223506_lonely1_v2": "", "20261217-223546_fear1_v2": "",
    "20261217-223637_headbanger_combo_v2": "", "20261217-223720_headbanger_combo_v2": "",
    "20261217-232749_dance3_v2": "borderline",  # "only the rods now": predicted as close as the 00:02 cheek touch
}
NO_HIT_MOVES = ("curious1", "amazed1", "downcast1", "yes1", "no1", "cheerful1", "welcoming2", "laughing2",
                "understanding2", "thoughtful2", "simple_nod", "yeah_nod")  # every run: "no visible change"
RETRACT = ("waiting", "mini-deep-sleep")  # gentle contacts by design (G6): reported, not used for the fit
GRID = 0.01
WITHIN_MM = 10.0  # pieces kept per tick: within this of the minimum


def label_runs():
    import glob

    out = {}
    for p in sorted(glob.glob(str(ROOT / "logs/ui/*.jsonl"))):
        n = os.path.basename(p)[:-6]
        move = n[16:].rsplit("_", 1)[0]
        if n in HITS:
            out[n] = ("hit", HITS[n])
        elif n in NO_HITS:
            out[n] = ("no hit", NO_HITS[n])
        elif move in NO_HIT_MOVES and n.endswith(("_off", "_on", "_v2")):
            out[n] = ("no hit", "")
        elif move in RETRACT and n.endswith(("_off", "_on", "_v2")):
            out[n] = ("retract", "")
    return out


def job(name):
    from reachy_collision.filter_v2 import HeadShell
    from reachy_collision.frames import world_to_body
    from reachy_collision.kinematics import Kinematics
    import overshoot_model as om
    from tracking_model import CoupledModel

    path = ROOT / f"logs/ui/{name}.jsonl"
    rows = [json.loads(line) for line in open(path)]
    if (not rows or rows[0].get("page") != "simple" or rows[0].get("speed") != 1.0
            or sum(r["event"] == "state" for r in rows) <= 100):
        return name, None
    run = om.load_run(path)
    if len(run["t"]) < 20 or not any(r["event"] == "tick" for r in rows):
        return name, None
    q = CoupledModel.load().predict(run["target"], GRID, run["measured"][0])
    win = om.playback_window(run)
    idx = np.clip(np.searchsorted(run["state_t"], run["t"], side="right") - 1, 0, len(run["states"]) - 1)
    kin, head = Kinematics(automatic_body_yaw=False), HeadShell("rim60")
    t, cmin, pieces, meas, prev = [], [], [], [], None
    for i in np.where(win)[0]:
        s = run["states"][idx[i]]["measured"]
        seed = prev if prev is not None else world_to_body(np.array(s["target_head_pose"]["m"], float).reshape(4, 4),
                                                          s["target_body_yaw"])
        F = kin.fk(np.r_[0.0, q[i, 1:]], seed)
        if not np.all(np.isfinite(F)):
            prev = None
            continue
        prev = F
        P = [(float(mm), math.degrees(math.atan2(w[1], w[0])) % 360) for mm, w in head.contacts(F, WITHIN_MM)]
        t.append(run["t"][i])
        cmin.append(min(mm for mm, _ in P))
        pieces.append(P)
        Fm = kin.fk(np.r_[0.0, run["measured"][i, 1:]], F)
        meas.append(float(head.contact(Fm)[0]) if np.all(np.isfinite(Fm)) else math.nan)
    return name, {"t": t, "cmin": cmin, "pieces": pieces, "measured": meas}


def approach_speed(t, c, window_s, band_mm):
    """Largest closing speed of c over the last window_s, counting only samples within band_mm of the shell."""
    t, c = np.asarray(t), np.asarray(c)
    v = np.zeros(len(c))
    if len(c) > 1:
        dc = -np.diff(c) / np.maximum(np.diff(t), 1e-6)
        near = (c[1:] < band_mm) & (c[:-1] < band_mm)
        v[1:] = np.where(near, dc, 0.0)
    out = np.empty_like(v)
    for k in range(len(v)):
        out[k] = v[(t >= t[k] - window_s + 1e-9) & (t <= t[k])].max()
    return np.maximum(out, 0.0)


def flatten(d, window_s, band_mm):
    """Every (tick, piece) of a run: clearance [mm], azimuth [deg], approach speed [mm/s], sector index."""
    v = approach_speed(d["t"], d["cmin"], window_s, band_mm)
    mm = np.array([p[0] for P in d["pieces"] for p in P])
    az = np.array([p[1] for P in d["pieces"] for p in P])
    vv = np.array([v[k] for k, P in enumerate(d["pieces"]) for _ in P])
    return mm, az, vv, (((az + 22.5) % 360) // 45).astype(int)


REGION = {"dance3_v2": ("FL",), "helpful1": ("FR",), "lonely1": ("FR",), "irritated2": ("FR",),
          "fear1": ("BL", "B"), "headbanger_combo": ("B", "BL", "BR"), "dance3_o": ("FL", "FR", "F")}  # from the notes


def region(n):
    for k, v in REGION.items():
        if k in n:
            return [SECTORS.index(s) for s in v]
    return list(range(8))


def need_flat(az, v, st, tau, cap, vfloor):
    """The filter's blended requirement (FilterV2.head_need) for arrays of azimuths and speeds."""
    xs, ys = blend_table(st)
    _, yt = blend_table(tau)
    _, yc = blend_table(cap)
    return np.interp(az, xs, ys) + np.minimum(np.interp(az, xs, yc), np.interp(az, xs, yt) * np.maximum(v - vfloor, 0.0))


def statics(flat, clear, tau, cap, vfloor):
    """Per sector, the largest static term (>= 0) that no no-hit violates with the filter's blending at the
    sector borders: closed form per sector, then lowered where a blended border still clips a no-hit."""
    st = np.full(8, 12.0)
    for n in clear:
        mm, _, v, sec = flat[n]
        lim = mm - np.minimum(cap[sec], tau[sec] * np.maximum(v - vfloor, 0.0))
        for s in range(8):
            m = sec == s
            if m.any():
                st[s] = min(st[s], float(lim[m].min()))
    st = np.maximum(st - 0.05, 0.0)
    st[2], st[6] = st[1], st[7]  # left <- front-left, right <- front-right (no labelled run there)
    for _ in range(40):
        worst = 0.0
        for n in clear:
            mm, az, v, sec = flat[n]
            r = mm - need_flat(az, v, st, tau, cap, vfloor)
            k = int(np.argmin(r))
            if r[k] < 0:
                a = az[k] % 360
                for s in {int(((a + 22.5) % 360) // 45), int(((a + 22.5 + 7.5) % 360) // 45),
                          int(((a + 22.5 - 7.5) % 360) // 45)}:  # the sector and the one it blends with
                    st[s] = max(st[s] + r[k] - 0.01, 0.0)
                worst = min(worst, r[k])
        st[2], st[6] = min(st[2], st[1]), min(st[6], st[7])
        if worst >= 0:
            break
    return st


def hit_scores(flat, hits, st, tau, cap, vfloor):
    out = []
    for n in hits:
        mm, az, v, sec = flat[n]
        r = mm - need_flat(az, v, st, tau, cap, vfloor)
        m = np.isin(sec, region(n))
        out.append(float(r[m].min()) if m.any() else 99.0)
    return out


def violates(flat, clear, st, tau, cap, vfloor):
    """True at the first no-hit that violates the rule (blended)."""
    return any(np.any(flat[n][0] - need_flat(flat[n][1], flat[n][2], st, tau, cap, vfloor) < 0) for n in clear)


TAUS, CAPS = (0.0, 0.02, 0.03, 0.045, 0.06, 0.08, 0.1, 0.13), (2.0, 4.0, 6.0, 8.0)
VFLOORS = (0.0, 10.0, 15.0, 20.0, 25.0, 30.0, 40.0)


def _search_vfloor(args):
    """Coordinate descent over the per-sector tau and cap for one vfloor (one worker)."""
    flat, hits, clear, vfloor = args
    tau, cap = np.full(8, 0.045), np.full(8, 4.0)
    for _ in range(2):
        for s in (0, 1, 3, 4, 5, 7):
            cand = []
            for t, c in itertools.product(TAUS, CAPS):
                tt, cc = tau.copy(), cap.copy()
                tt[s], cc[s] = t, c
                tt[2], tt[6], cc[2], cc[6] = tt[1], tt[7], cc[1], cc[7]
                st = statics(flat, clear, tt, cc, vfloor)
                if violates(flat, clear, st, tt, cc, vfloor):
                    continue
                r = hit_scores(flat, hits, st, tt, cc, vfloor)
                cand.append(((sum(x < 0 for x in r), -max(r), -t, -c), t, c))
            if cand:
                _, tau[s], cap[s] = max(cand)
        tau[2], tau[6], cap[2], cap[6] = tau[1], tau[7], cap[1], cap[7]
    st = statics(flat, clear, tau, cap, vfloor)
    r = hit_scores(flat, hits, st, tau, cap, vfloor)
    return (sum(x < 0 for x in r), -max(r)), st, tau, cap, vfloor, r


def search(flat, hits, clear, workers=7):
    """Bounded search (about 2 min on 7 workers): one vfloor per worker, coordinate descent within it."""
    with ProcessPoolExecutor(workers) as ex:
        res = list(ex.map(_search_vfloor, [(flat, hits, clear, v) for v in VFLOORS]))
    return max(res, key=lambda x: x[0])[1:]


def blend_table(values):
    """Sector values (8,) -> (azimuths, values) for np.interp, flat over each sector, blended over +-7.5 deg."""
    BLEND_DEG = 7.5  # as reachy_collision.filter_v2.BLEND_DEG
    xs, ys = [], []
    for k, v in enumerate(values):
        c = 45.0 * k
        xs += [c - 22.5 + BLEND_DEG, c + 22.5 - BLEND_DEG]
        ys += [v, v]
    xs, ys = np.array(xs), np.array(ys)
    return np.r_[xs[-1] - 360, xs, xs[0] + 360], np.r_[ys[-1], ys, ys[0]]


def run_score(d, static, tau, vfloor, cap, window_s, band_mm):
    """min over the run of (clearance - requirement) and where (sector, time, clearance, speed); the filter's
    blended requirement (reachy_collision.filter_v2.FilterV2.head_need)."""
    v = approach_speed(d["t"], d["cmin"], window_s, band_mm)
    xs, ys_s = blend_table(static)
    _, ys_t = blend_table(tau)
    _, ys_c = blend_table(cap)
    best = (math.inf, None)
    for k, P in enumerate(d["pieces"]):
        for mm, az in P:
            need = np.interp(az, xs, ys_s) + min(np.interp(az, xs, ys_c), np.interp(az, xs, ys_t) * max(v[k] - vfloor, 0.0))
            if mm - need < best[0]:
                best = (mm - need, (SECTORS[int(((az + 22.5) % 360) // 45)], d["t"][k], mm, float(v[k])))
    return best


def main():
    from reachy_collision.filter_v2 import V2Config

    labels = label_runs()
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        data = {n: d for n, d in ex.map(job, sorted(labels)) if d is not None}
    cfg = V2Config()
    window_s, band_mm = cfg.head_window_s, cfg.head_speed_band_mm
    hits = [n for n in data if labels[n][0] == "hit"]
    clear = [n for n in data if labels[n][0] == "no hit"]
    lines = [f"head rule calibration (#42): {len(hits)} labelled head contacts, {len(clear)} no-hits; predicted with "
             f"the coupled tracking model; approach speed over {window_s * 1e3:.0f} ms within {band_mm:.0f} mm"]
    # Where and how fast the runs come closest (predicted): per sector, min clearance and the speed there.
    lines.append("closest predicted approach per run: sector, clearance [mm] @ approach speed [mm/s] (measured min)")
    for n in sorted(data, key=lambda n: (labels[n][0], n)):
        d = data[n]
        v = approach_speed(d["t"], d["cmin"], window_s, band_mm)
        k = int(np.argmin(d["cmin"]))
        az = min(d["pieces"][k])[1]
        lines.append(f"  {labels[n][0]:7s} {n:40s} {SECTORS[int(((az + 22.5) % 360) // 45)]:2s} {d['cmin'][k]:6.2f} @ "
                     f"{v[k]:5.0f} (meas {np.nanmin(d['measured']):6.2f}) {labels[n][1]}")
    # Search: one vfloor for all sectors; per sector tau and cap (coordinate descent over a grid) and the largest
    # static term that no no-hit violates (closed form on the flattened ticks x pieces, floored at 0: a slow
    # approach may not be predicted into contact). Objective: hits caught in their labelled region, then the worst
    # hit's distance to the boundary. Left and right have no labelled run near them: they take the front-left and
    # front-right values.
    flat = {n: flatten(data[n], window_s, band_mm) for n in data}
    fit_clear = [n for n in clear if labels[n][1] != "borderline"]
    sv, tau, cap, vfloor, res = search(flat, hits, fit_clear)
    caught = sum(r < 0 for r in res)
    lines.append(f"search ({len(fit_clear)} no-hits as constraints, hits in their labelled region): vfloor {vfloor:g} "
                 f"mm/s; per sector static / tau / cap: " + ", ".join(
                     f"{s} {a:.2f} / {b:.3f} / {c:g}" for s, a, b, c in zip(SECTORS, sv, tau, cap))
                 + f"; hits caught {caught}/{len(hits)}, worst hit {max(res):+.2f} mm")
    # The configured rule (filter_v2_config.json), per run.
    st, ta, ca = (np.array([getattr(cfg, k)[a] for a in sorted(getattr(cfg, k))])
                  for k in ("head_static_mm", "head_tau_s", "head_cap_mm"))
    lines.append("configured rule (filter_v2_config.json): per sector static / tau / cap " + ", ".join(
        f"{s} {a:g} / {b:g} / {c:g}" for s, a, b, c in zip(SECTORS, st, ta, ca)) + f"; vfloor {cfg.head_vfloor_mm_s:g} "
        f"mm/s, margin {cfg.head_margin_mm:g} mm. score = min of clearance - requirement (< 0: contact predicted), where")
    table = {}
    worst = {"hit": (-math.inf, ""), "no hit": (math.inf, "")}
    for n in sorted(data, key=lambda n: (labels[n][0], n)):
        sc, where = run_score(data[n], st, ta, cfg.head_vfloor_mm_s, ca, window_s, band_mm)
        table[n] = {"label": labels[n][0], "note": labels[n][1], "score": sc, "where": where}
        if labels[n][0] == "hit":
            worst["hit"] = max(worst["hit"], (sc, n))
        elif labels[n][0] == "no hit":
            worst["no hit"] = min(worst["no hit"], (sc, n))
        s, t, mm, v = where
        lines.append(f"  {labels[n][0]:7s} {n:40s} score {sc:+6.2f} at {s:2s} t {t:5.2f} s, {mm:5.2f} mm @ {v:4.0f} mm/s")
    lines.append(f"worst hit {worst['hit'][0]:+.2f} ({worst['hit'][1]}), worst no-hit {worst['no hit'][0]:+.2f} "
                 f"({worst['no hit'][1]})")
    (ROOT / "experiments/05_filter_v2/results/head_rule.txt").write_text("\n".join(lines) + "\n")
    (ROOT / "experiments/05_filter_v2/results/head_rule.json").write_text(json.dumps({"search": {"vfloor_mm_s": vfloor, "static_mm": sv.tolist(),
                                                                        "tau_s": tau.tolist(), "cap_mm": cap.tolist()},
                                                             "runs": table}, indent=1, default=float) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
