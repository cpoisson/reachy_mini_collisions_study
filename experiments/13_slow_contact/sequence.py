# ruff: noqa
"""Live, no reset between moves: a move, then waiting (the 'fast move then waiting' replay of the strategy)."""
import json, os, sys
import numpy as np
os.environ.setdefault("HF_HUB_OFFLINE", "1")
exec(open(__import__('pathlib').Path(__file__).with_name('replay.py')).read().split("def main():")[0])
from reachy_mini_safeshell._core.moves import Trajectory
rows = []
w = load_move("waiting")
for first in ("neutral", "dying1", "lonely1", "curious1", "mini-deep-sleep"):
    if first == "neutral":
        heads, yaws = [np.eye(4)] * 25, [0.0] * 25
    else:
        m = load_move(first); heads, yaws = list(m.head), list(m.body_yaw)
    n0 = len(heads)
    H = np.array(heads + list(w.head)); Y = np.array(yaws + list(w.body_yaw))
    tr = Trajectory("seq", "x", np.arange(len(H)) * 0.02, H, Y)
    f = PredictiveFilter(PROF.native(), RM, causal=True, overrides=json.dumps(dict(rate_hz=50.0, max_queries=600)))
    f.seed_measured(np.ascontiguousarray(H[0], float), float(Y[0]))
    al, og = [], []
    for k in range(len(H)):
        f.step(np.ascontiguousarray(H[k], float), float(Y[k]), 0.0)
        al.append("allowed" in f.last["flags"]); og.append(f.last["target_head_mm"])
    al, og = np.array(al[n0:]), np.array(og[n0:])
    rows.append(dict(before=first, waiting_allowed=int(al.sum()), waiting_frames=len(al), waiting_min_gap=float(og.min()),
                     waiting_last_gap=float(og[-1])))
    print(rows[-1], flush=True)
json.dump(rows, open(sys.argv[1], "w"), indent=1)
