"""Build a clearance lookup table over a reduced pose parameterisation.

Table value at a grid node = min over the "bounded" dims (sampled on a small grid,
including the bounds) of the signed head/shell distance [mm], for one collision
model. Stored as int16 in 0.1 mm units (float32 also saved for analysis).

Usage: python build_table.py --model simple --dims z,roll,pitch,yaw --step 5,5,5,5 --xb -30,26 --yb -40,40
       python build_table.py --model mesh   --dims x,z,roll,pitch,yaw --step 8,5,5,5,5 --yb -40,40
"""

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"  # this experiment's committed outputs
sys.path.insert(0, str(ROOT / "experiments/shared"))

import argparse
import itertools
import multiprocessing as mp
import os
import time

import numpy as np

from common import Clearance, pose_from_q

RANGES = {  # table domain (mm / deg). Outside = unsafe.
    "x": (-32, 32),
    "y": (-40, 40),
    "z": (-50, 40),
    "roll": (-40, 40),
    "pitch": (-40, 40),
    "yaw": (-90, 90),
}
IDX = {"x": 0, "y": 1, "z": 2, "roll": 3, "pitch": 4, "yaw": 5}

_clr = None


def _init(model):
    global _clr
    _clr = Clearance(model)


def _work(qs):
    return np.array([_clr(pose_from_q(q)) for q in qs])


def axis(lo, hi, step):
    n = int(np.ceil((hi - lo) / step - 1e-9)) + 1
    return lo + step * np.arange(n)


def build(model, dims, steps, bounded, nb=5, procs=None):
    axes = [axis(*RANGES[d], s) for d, s in zip(dims, steps)]
    bsamples = [np.linspace(lo, hi, nb if d == "y" else 3) for d, (lo, hi) in bounded.items()]
    bdims = list(bounded.keys())
    shape = tuple(len(a) for a in axes)
    nodes = np.array(list(itertools.product(*axes)))
    combos = np.array(list(itertools.product(*bsamples))) if bdims else np.zeros((1, 0))
    Q = np.zeros((len(nodes) * len(combos), 6))
    for j, d in enumerate(dims):
        Q[:, IDX[d]] = np.repeat(nodes[:, j], len(combos))
    for j, d in enumerate(bdims):
        Q[:, IDX[d]] = np.tile(combos[:, j], len(nodes))
    Q[:, :3] *= 1e-3
    Q[:, 3:] = np.deg2rad(Q[:, 3:])
    t = time.time()
    chunks = np.array_split(Q, max(1, len(Q) // 2000))
    with mp.Pool(procs or os.cpu_count(), initializer=_init, initargs=(model,)) as pool:
        D = np.concatenate(pool.map(_work, chunks))
    build_s = time.time() - t
    D = D.reshape(len(nodes), len(combos)).min(axis=1).reshape(shape) * 1e3  # mm
    return dict(axes=axes, D=D.astype(np.float32), build_s=build_s, n_evals=len(Q), dims=dims,
                steps=steps, bounded=bounded, model=model, procs=procs or os.cpu_count())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default="simple")
    ap.add_argument("--dims", default="z,roll,pitch,yaw")
    ap.add_argument("--step", default="5,5,5,5")
    ap.add_argument("--xb", default="-30,26")
    ap.add_argument("--yb", default="-40,40")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    dims = a.dims.split(",")
    steps = [float(s) for s in a.step.split(",")]
    bounded = {}
    if "x" not in dims:
        bounded["x"] = tuple(float(v) for v in a.xb.split(","))
    if "y" not in dims:
        bounded["y"] = tuple(float(v) for v in a.yb.split(","))
    T = build(a.model, dims, steps, bounded)
    out = a.out or f"{RES}/table_{a.model}_{'-'.join(dims)}_{a.step.replace(',', '-')}.npz"
    D16 = np.clip(np.round(T["D"] * 10), -32768, 32767).astype(np.int16)
    np.savez(out, D=T["D"], D16=D16, axes=np.array(T["axes"], dtype=object), dims=dims, steps=steps,
             bounded=str(bounded), model=a.model, build_s=T["build_s"], n_evals=T["n_evals"], procs=T["procs"])
    print(f"{out}: shape {T['D'].shape} cells {T['D'].size} int16 {D16.nbytes/1e6:.2f} MB, "
          f"{T['n_evals']} evals in {T['build_s']:.1f} s on {T['procs']} procs "
          f"(~{T['build_s']*T['procs']:.0f} core-s)")
