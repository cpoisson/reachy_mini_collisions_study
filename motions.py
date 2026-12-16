"""Load named motions as 50 Hz sequences of (t, T_sdk world head pose, body_yaw).

Conventions (verified): SDK world frame x forward, y left, z up (reachy_mini.py
look_at_world docstring); the emotion "head" matrix is the world-frame target passed
to set_target(head=..., body_yaw=...); IK takes the world pose + body yaw. Hence
yaw > 0 = head turns left; relative yaw = head world yaw - body yaw.
"""

import glob
import json
import os

import numpy as np
from reachy_mini_dances_library.dance_move import DanceMove

EMO_REV = "1e0cb80386adcd85b79bebe2e1c4fa7959a1a3f6"
DT = 0.02
SUSPECTS = [
    "dance:headbanger_combo",  # user report 1: "head bang"
    "emo:helpful1",  # user report 2: body right, head slightly left (rel ~48 deg)
    "emo:no_excited1",
    "emo:cheerful1",
    "emo:curious1",
    "emo:dying1",
    "emo:dance2",
    "emo:dance3",
    "dance:side_peekaboo",
    "emo:waiting",
]
# 13 moves with observed hit / no-hit labels (data/played_2026-12-16)
LABELLED = ["emo:dying1", "emo:dance2", "emo:dance3", "dance:side_peekaboo", "emo:fear1", "emo:lonely1",
            "emo:curious1", "emo:amazed1", "emo:downcast1", "emo:welcoming2", "emo:relief1", "emo:waiting", "emo:proud3"]


def emotions_dir():
    d = os.environ.get("EMO_DIR")
    if d:
        return d
    from huggingface_hub import snapshot_download

    return snapshot_download("pollen-robotics/reachy-mini-emotions-library", repo_type="dataset",
                             revision=EMO_REV, allow_patterns=["*.json"])


def load(name, beats_cycles=4):
    """Returns t [s], T [n,4,4] world head pose, by [n] body yaw. Emotions are
    resampled at 50 Hz (sample-and-hold on keyframes); dances use default params."""
    kind, n = name.split(":", 1)
    if kind == "emo":
        d = json.load(open(os.path.join(emotions_dir(), n + ".json")))
        t0 = np.array(d["time"])
        ts = np.arange(t0[0], t0[-1], DT)
        idx = np.clip(np.searchsorted(t0, ts), 0, len(t0) - 1)
        T = np.array([d["set_target_data"][i]["head"] for i in idx], dtype=float)
        by = np.array([d["set_target_data"][i].get("body_yaw", 0.0) for i in idx], dtype=float)
        return ts - ts[0], T, by
    mv = DanceMove(n)
    ts = np.arange(0, mv.duration * beats_cycles, DT)
    T = np.array([mv.evaluate(t)[0] for t in ts])
    return ts, T, np.zeros(len(ts))


def with_entry_blend(t, T, by, T0=None, by0=0.0, blend=0.6):
    """Prepend the linear 0.6 s entry blend from the current pose (default neutral)."""
    from reachy_mini.utils.interpolation import linear_pose_interpolation

    T0 = np.eye(4) if T0 is None else T0
    nb = int(round(blend / DT))
    Tb = [linear_pose_interpolation(T0, T[0], k / nb) for k in range(nb)]
    byb = [by0 + (by[0] - by0) * k / nb for k in range(nb)]
    return (np.r_[np.arange(nb) * DT - blend, t], np.r_[np.array(Tb), T], np.r_[byb, by])


def all_names():
    names = ["emo:" + os.path.basename(f)[:-5] for f in sorted(glob.glob(os.path.join(emotions_dir(), "*.json")))]
    from reachy_mini_dances_library.collection.dance import AVAILABLE_MOVES

    return names + ["dance:" + n for n in AVAILABLE_MOVES]
