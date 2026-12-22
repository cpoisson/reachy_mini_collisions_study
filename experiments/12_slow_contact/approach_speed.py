"""How fast does the head close in on the shell? Library moves as commanded, recorded runs as measured.

Gap: signed head-shell clearance of the reachy-mini-safeshell package (pollen-fine). Speed: decrease of the gap over
60 ms. The recorded runs are in logs/ui, which is not published: without them only the library table is written.

    HF_HUB_OFFLINE=1 python experiments/12_slow_contact/approach_speed.py [--logs logs/ui]
"""
import argparse
import json
import re
from pathlib import Path

import numpy as np
from reachy_mini_safeshell import Envelope, load
from reachy_mini_safeshell._core.check import library_names
from scipy.spatial.transform import Rotation, Slerp

from reachy_collision.frames import world_to_body

HERE = Path(__file__).resolve().parent
DT, LAG = 0.02, 3  # 60 ms
LABELLED = ("waiting mini-deep-sleep fear1 headbanger_combo lonely1 irritated2 helpful1 dance2 dance3 side_peekaboo "
            "scared1 dying1 curious1").split()
HEAD = "| {} | lowest gap mm | speed <6 mm | speed <3 mm | speed <0 mm | azimuth deg | time <3 mm s |\n|---|---|---|---|---|---|---|"


def row(env, name, T):
    g = np.array([env.clearance_body(X, witness=False) for X in T])
    v = np.zeros(len(g))
    v[LAG:] = (g[:-LAG] - g[LAG:]) / (LAG * DT)
    sp = [f"{v[g < lim].max():.1f}" if (g < lim).any() else "-" for lim in (6, 3, 0)]
    i = int(np.argmin(g))
    w = T[i] @ np.r_[env.clearance_body(T[i]).witness_head, 1]
    return g.min(), f"| {name} | {g.min():.2f} | {' | '.join(sp)} | {np.degrees(np.arctan2(w[1], w[0])) % 360:.0f} | {(g < 3).sum() * DT:.1f} |"


def measured(path):
    """Measured body-frame head poses of a run, at 50 Hz; None when it was stopped before 2 s."""
    rows = [json.loads(x) for x in open(path)]
    ticks = [r for r in rows if r["event"] == "tick"]
    if not ticks or ticks[-1]["trajectory_s"] < 2:
        return None
    t0, end, t, T = ticks[0]["scheduled"] - ticks[0]["trajectory_s"], ticks[-1]["trajectory_s"], [], []
    for r in rows:
        if r["event"] == "state" and 0 <= (s := r["received"] - t0) <= end and (not t or s > t[-1]):
            m = r["measured"]
            t.append(s)
            T.append(world_to_body(np.array(m["head_pose"]["m"], float).reshape(4, 4), m["body_yaw"]))
    T, ts = np.array(T), np.arange(t[0], t[-1], DT)
    out = np.tile(np.eye(4), (len(ts), 1, 1))
    out[:, :3, :3] = Slerp(t, Rotation.from_matrix(T[:, :3, :3]))(ts).as_matrix()
    for k in range(3):
        out[:, k, 3] = np.interp(ts, t, T[:, k, 3])
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--logs", type=Path, default=HERE.parents[1] / "logs/ui")
    a = ap.parse_args()
    env, lib = Envelope("pollen-fine"), []
    for name in library_names():
        tr = load(name)
        g, line = row(env, name, np.array([world_to_body(h, b) for h, b in zip(tr.head, tr.body_yaw)]))
        if g < 6:
            lib.append(line)
    out = ["# Library moves as commanded, those that come within 6 mm (mm/s)\n", HEAD.format("move"), *lib]
    runs = [p for p in sorted(a.logs.glob("*.jsonl")) if re.sub(r"^\d+-\d+_", "", p.stem).startswith(tuple(m + "_" for m in LABELLED))]
    rec = [row(env, p.stem, T)[1] for p in runs if (T := measured(p)) is not None]
    if rec:
        out += ["\n# Recorded runs of the labelled moves, as measured (mm/s)\n", HEAD.format("run"), *rec]
    (HERE / "results/approach_speed.md").write_text("\n".join(out) + "\n")
    print(len(lib), "library moves,", len(rec), "runs")


if __name__ == "__main__":
    main()
