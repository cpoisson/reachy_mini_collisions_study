"""SafeShell's live filter on rim60 and on Pollen's fine meshes, over the whole library: contacts left, motion changed.

Clearances are judged with rim60, on the poses sent. See README.md for the environment."""

import glob
import json
import os
from multiprocessing import Pool
from pathlib import Path

import numpy as np
import reachy_mini_safeshell as s
from reachy_mini_safeshell._core._cache import reachy_mini_dir
from reachy_mini_safeshell._core._ext import native
from reachy_mini_safeshell._core.geometry import get_profile

SHAPES = ("rim60", "pollen-fine")
RETRACT = ("mini-deep-sleep", "waiting", "toc-toc-toc")


def one(job):
    shape, name = job
    move = s.load(name)
    dt = float(np.median(np.diff(move.t)))
    f = native.FilterV2(get_profile(shape).native(), str(reachy_mini_dir()), None, causal=True,
                        overrides=json.dumps(dict(rate_hz=1 / dt, max_queries=600, mode="enforce")))
    try:
        f.seed_measured(np.ascontiguousarray(move.head[0], float), float(move.body_yaw[0]))
    except ValueError:  # the first pose is out of reach: the filter seeds from the request
        pass
    sent, last = [], np.array(move.head[0])
    for k, (head, yaw) in enumerate(zip(move.head, move.body_yaw)):
        out, _, _, _, flags = f.step(np.ascontiguousarray(head, float), float(yaw), (k + 1) * dt, move.name)
        if "no_safe_output" not in flags:
            last = np.asarray(out)
        sent.append(last)
    sent = np.array(sent)
    d = np.linalg.norm(move.head[:, :3, 3] - sent[:, :3, 3], axis=1) * 1e3
    after = s.Trajectory(move.name, move.source, move.t, sent, move.body_yaw, move.antennas)
    return dict(shape=shape, move=move.name, ticks=len(sent), mean_mm=float(d.mean()), max_mm=float(d.max()),
                before_mm=s.check(move).min_clearance_mm, after_mm=s.check(after).min_clearance_mm)


def main():
    from huggingface_hub import snapshot_download
    from reachy_mini_dances_library.collection.dance import AVAILABLE_MOVES

    d = snapshot_download("pollen-robotics/reachy-mini-emotions-library", repo_type="dataset", local_files_only=True)
    names = [f"emo:{Path(p).stem}" for p in sorted(glob.glob(d + "/**/*.json", recursive=True))]
    names += [f"dance:{n}" for n in AVAILABLE_MOVES]
    with Pool(min(8, os.cpu_count() or 1)) as pool:
        rows = pool.map(one, [(g, n) for g in SHAPES for n in names])
    lines = [f"{len(names)} moves; the first columns leave out the {len(RETRACT)} retract moves", "",
             f"{'shape':12} contacts left  moves changed > 1 mm  mean change [mm]"]
    for g in SHAPES:
        r = [x for x in rows if x["shape"] == g and x["move"] not in RETRACT]
        mean = np.average([x["mean_mm"] for x in r], weights=[x["ticks"] for x in r])
        lines.append(f"{g:12} {sum(x['after_mm'] < 0 for x in r):13d} {sum(x['max_mm'] > 1 for x in r):21d} {mean:17.2f}")
    by = {(x["shape"], x["move"]): x for x in rows}
    lines += ["", f"{'move':22} before | rim60: after, mean, max | pollen-fine: after, mean, max   [mm]"]
    for n in dict.fromkeys(x["move"] for x in rows):
        a, b = by["rim60", n], by["pollen-fine", n]
        lines.append(f"{n:22} {a['before_mm']:6.1f} | " + " | ".join(
            f"{x['after_mm']:6.1f} {x['mean_mm']:6.2f} {x['max_mm']:6.1f}" for x in (a, b)))
    text = "\n".join(lines) + "\n"
    (Path(__file__).parent / "results/library.txt").write_text(text)
    print("\n".join(lines[:6]))


if __name__ == "__main__":
    main()
