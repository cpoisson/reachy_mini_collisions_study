# ruff: noqa
"""Per-tick cost (Rust cost_s) and GJK queries, live (seeded, untagged) and protect, on named moves; all ticks pooled."""
import json, os, sys
import numpy as np
os.environ.setdefault("HF_HUB_OFFLINE", "1")
exec(open(__import__('pathlib').Path(__file__).with_name('replay.py')).read().split("def main():")[0])
MOVES = ["waiting", "mini-deep-sleep", "toc-toc-toc", "wake-mini-up", "lonely1", "dying1", "side_peekaboo",
         "headbanger_combo", "fear1", "grid_snap", "curious1", "cheerful1", "helpful1", "dance2"]
res = {}
for mode in ("live", "protect"):
    c, q = [], []
    per = {}
    for n in MOVES:
        m = load_move(n)
        if mode == "live":
            f = PredictiveFilter(PROF.native(), RM, causal=True, overrides=json.dumps(dict(rate_hz=50.0, max_queries=600)))
            f.seed_measured(np.ascontiguousarray(m.head[0], float), float(m.body_yaw[0]))
            cc, qq = [], []
            for k in range(len(m.t)):
                f.step(np.ascontiguousarray(m.head[k], float), float(m.body_yaw[k]), 0.0)
                cc.append(f.last["cost_s"]); qq.append(f.last["queries"])
        else:
            f = PredictiveFilter(PROF.native(), RM, overrides=json.dumps({"rate_hz": 50.0}))
            r = f.run(np.ascontiguousarray(m.head, float), [float(x) for x in m.body_yaw], n)
            cc, qq = list(r["cost_s"]), list(r["queries"])
        per[n] = [float(np.percentile(cc, 50) * 1e6), float(np.percentile(cc, 99) * 1e6), float(np.max(cc) * 1e6), float(np.max(qq))]
        c += cc; q += qq
    c = np.array(c) * 1e6; q = np.array(q)
    res[mode] = dict(us=[float(np.percentile(c, 50)), float(np.percentile(c, 99)), float(c.max())],
                     q=[float(np.percentile(q, 50)), float(np.percentile(q, 99)), float(q.max())], ticks=len(c), per=per)
    print(mode, res[mode]["us"], res[mode]["q"], flush=True)
json.dump(res, open(sys.argv[1], "w"), indent=1)
