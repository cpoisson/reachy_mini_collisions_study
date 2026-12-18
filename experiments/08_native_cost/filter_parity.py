"""Parity of the native filter with the Python reference filter over the whole library (107 moves).

Usage: HF_HUB_OFFLINE=1 python experiments/08_native_cost/filter_parity.py   -> experiments/08_native_cost/results/filter_parity_mac.txt

Two references per setting: the Python filter as is (coal distances) and the Python filter on the native
(parry3d) distances, which isolates the port from the coal/parry difference. Tolerance 0.1 mm / 0.1 deg and the
same tick class on every tick. The native filter runs without a query budget (Python semantics).
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "experiments", "shared")]
from glue import NativeEnvelope, build_filter, run_native  # noqa: E402
from reachy_collision import Envelope  # noqa: E402
from reachy_collision.filter import FilterConfig  # noqa: E402
from reachy_collision.frames import pose_delta  # noqa: E402
from reachy_collision.kinematics import Kinematics  # noqa: E402
from reachy_collision.moves import dance_names, emotion_names, load_move  # noqa: E402
from reachy_collision.offline import run  # noqa: E402

MOVES = ["emo:" + n for n in emotion_names()] + ["dance:" + n for n in dance_names()]
kin = Kinematics()
lines = []


def say(s):
    print(s)
    lines.append(s)


def cmp(py, nat):
    bad, dl, da = 0, 0.0, 0.0
    for a, b in zip(py, nat):
        if a is None:
            continue
        l, g = pose_delta(a.pose, b["pose"])
        dl, da = max(dl, l * 1e3), max(da, math.degrees(g), math.degrees(abs(a.body_yaw - b["body_yaw"])))
        bad += a.cls != b["cls"]
    return bad, dl, da


for geo, margin in (("pollen-coarse", 5.0), ("pollen-coarse", 8.0), ("rim60", 3.0)):
    refs = {"coal": Envelope(geo), "native distances": NativeEnvelope(build_filter(geo), geo)}
    for ref, env in refs.items():
        ok, ticks, out = 0, 0, []
        for name in MOVES:
            tr = load_move(name)
            cfg = FilterConfig(margin_mm=margin)
            _, py = run(tr, cfg, env, kin, tag=name)
            _, nat = run_native(tr, cfg, geo, tag=name, max_queries=None)
            bad, dl, da = cmp(py, nat)
            ticks += len(tr)
            if bad == 0 and dl <= 0.1 and da <= 0.1:
                ok += 1
            else:
                out.append(f"    {name:24s} class mismatches {bad:4d}/{len(tr)}, max {dl:.3f} mm {da:.3f} deg")
        say(f"{geo} {margin:g} mm, reference = Python filter on {ref}: {ok}/{len(MOVES)} moves within 0.1 mm / 0.1 deg "
            f"with the same class on every tick ({ticks} ticks)")
        lines.extend(out)
        print("\n".join(out))
open(os.path.join(HERE, "results", "filter_parity_mac.txt"), "w").write("\n".join(lines) + "\n")
