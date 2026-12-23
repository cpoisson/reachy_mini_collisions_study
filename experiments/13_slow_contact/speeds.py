# ruff: noqa
"""Max closing speed of the head while the gentle-approach rule is on, within 6 mm of the shell: the output's gap
(commanded) and the predicted measured gap, over 60 ms. Branch build; main with tags for the three listed moves."""
import json, os, sys
import numpy as np
os.environ.setdefault("HF_HUB_OFFLINE", "1")
exec(open(__import__('pathlib').Path(__file__).with_name('replay.py')).read().split("def main():")[0])
TAGGED = len(sys.argv) > 2
def vmax(g, mask):
    g = np.asarray(g, float); v = np.full(len(g), np.nan); v[3:] = (g[:-3] - g[3:]) / 0.06
    m = mask & (g < 6.0) & np.isfinite(v)
    return float(v[m].max()) if m.any() else None
rows = {}
for n in ("waiting", "mini-deep-sleep", "toc-toc-toc", "wake-mini-up", "grid_snap"):
    if TAGGED and n not in THREE: continue
    m = load_move(n); tag = n if TAGGED else None
    s, r = protect_run(m, tag)
    al = np.array(["allowed" in x for x in r["flags"]]) if not TAGGED else np.ones(len(m.t), bool)
    ph, _, _ = pred(r["body_pose"])
    row = dict(protect=(vmax(r["target_head_mm"], al), vmax(ph, al)))
    for seeded in (True, False):
        f = PredictiveFilter(PROF.native(), RM, causal=True, overrides=json.dumps(dict(rate_hz=50.0, max_queries=600)))
        if seeded: f.seed_measured(np.ascontiguousarray(m.head[0], float), float(m.body_yaw[0]))
        og, al, body = [], [], []
        for k in range(len(m.t)):
            f.step(np.ascontiguousarray(m.head[k], float), float(m.body_yaw[k]), 0.0, tag)
            og.append(f.last["target_head_mm"]); al.append("allowed" in f.last["flags"]); body.append(f.last["body_pose"])
        ph, _, _ = pred(body)
        row["live_seeded" if seeded else "live_unseeded"] = (vmax(og, np.array(al)), vmax(ph, np.array(al)))
    rows[n] = row; print(n, row, flush=True)
json.dump(rows, open(sys.argv[1], "w"), indent=1)
