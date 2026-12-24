"""Independent safety check of the package's causal mode (cpoisson/reachy-mini-safeshell#20).

``SafePoseFilter`` (defaults) gets each of the 45 parity moves one target at a time, as an app sends them, with the
move's name as tag (ignored since 0.1.0a3). What it sends is judged by this study's Python only: the daemon's IK resolves the body yaw,
``predict_move`` predicts the measured poses, and coal measures the clearances. Nothing the package predicts or
reports about its own output enters the verdict. The unfiltered moves go through the same judge.

Verdicts are those of parity_safeshell.py: a head contact when the head rule is negative, a rod contact when the rod
criterion is. Two shells: ``pollen-fine``, the one the package filters with, and ``rim60``, this study's reference.

    pip install <checkout of reachy-mini-safeshell>
    HF_HUB_OFFLINE=1 python experiments/10_parity_safeshell/causal_check.py               # -> results/causal_check.{txt,json}
    HF_HUB_OFFLINE=1 python experiments/10_parity_safeshell/causal_check.py --golden OUT  # and the package's test values (its tests/data/causal_reference.json)
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))  # the workers do not have it
from parity_safeshell import LIBRARY, ROOT, load  # also puts the study last on sys.path

SHELLS = ("pollen-fine", "rim60")
OUT = ROOT / "experiments/10_parity_safeshell/results"


def replay(m):
    """The targets of a move through SafePoseFilter: [(pose, body yaw) or None when it raised NoSafeOutput], classes,
    flags."""
    import reachy_mini_safeshell as ss

    assert "site-packages" in ss.__file__, f"not the installed package: {ss.__file__}"
    f = ss.SafePoseFilter()
    sent, cls, flags = [], Counter(), Counter()
    for H, by in zip(m.head, m.body_yaw):
        try:
            sent.append(f.step(H, float(by), m.name))
            cls[f.last["cls"]] += 1
        except ss.NoSafeOutput:
            sent.append(None)
            cls["no_safe_output"] += 1
        flags.update(f.last["flags"])
    return sent, dict(cls), dict(flags)


def body_poses(f_py, sent):
    """Body-frame head pose the daemon commands at each tick from the first one sent: with nothing sent, or no IK
    solution, it keeps its last joints; beyond the joint limits, the joints are clamped."""
    from reachy_collision.frames import world_to_body

    out = []
    for s in sent:
        T = None
        if s is not None:
            H, by = np.asarray(s[0], float), float(s[1])
            j = f_py.kin.ik(H, by)
            if np.all(np.isfinite(j)):
                if not f_py.kin.within_limits(j):
                    j = f_py.kin.clamp(j)
                    H = f_py.kin.fk(j, H)
                if np.all(np.isfinite(H)):
                    T = world_to_body(H, float(j[0]))
        if T is None and out:
            T = out[-1]
        if T is not None:
            out.append(T)
    return out


def judge(f_py, sent):
    from reachy_collision.filter_v2 import predict_move

    bp = body_poses(f_py, sent)
    if not bp:
        return None
    start = len(sent) - len(bp)
    p = predict_move(f_py, bp)
    hr, rod = p["head_rule"], p["rod"]
    first = lambda bad: int(np.argmax(bad)) + start if bad.any() else None  # noqa: E731
    return dict(head_contact=bool((hr < 0).any()), rod_contact=bool((rod < 0).any()),
                head_rule=float(np.nanmin(hr)), rod=float(np.nanmin(rod)),
                head_mm=float(np.nanmin(p["head"])), rod_mm=float(np.nanmin(p["rod_c"])),
                first_head=first(hr < 0), first_rod=first(rod < 0),
                contact_ticks=int(((hr < 0) | (rod < 0)).sum()),
                unjudged=int((~np.isfinite(hr) | ~np.isfinite(rod)).sum()) + start)


def job(name):
    from reachy_collision.filter_v2 import FilterV2, V2Config

    m = load(name)
    assert np.allclose(np.diff(m.t), 0.02), name  # SafePoseFilter's default rate
    sent, cls, flags = replay(m)
    raw = list(zip(m.head, m.body_yaw))
    r = dict(move=name, n=len(m.t), cls=cls, flags=flags)
    for shell in SHELLS:
        f_py = FilterV2(V2Config(), use_native=False, geometry=shell)
        assert f_py.head.backend == "coal"
        r[shell] = dict(unfiltered=judge(f_py, raw), causal=judge(f_py, sent))
    return r


def verdict(j):
    if j is None:
        return "nothing sent"
    hit = [f"{k} @{j['first_' + k]}" for k in ("head", "rod") if j[k + "_contact"]]
    return "+".join(hit) or "ok"


def table(rows):
    L = ["reachy-mini-safeshell's causal mode (SafePoseFilter, defaults), judged by this study's Python (predict_move, coal).",
         "head, rod: min predicted clearance [mm] (rod: centre line to the rim band). rule: min head rule / rod criterion "
         "[mm], a contact below 0.", "Verdict: contact @ first failing tick. held includes fallback; none: NoSafeOutput."]
    for shell in SHELLS:
        L += ["", f"Shell {shell}", f"{'move':20s} {'ticks':>5s} {'held':>4s} {'proj':>4s} {'none':>4s} | "
              f"{'unfiltered':22s} {'head':>7s} {'rod':>6s} | {'causal':22s} {'head':>7s} {'rod':>6s} {'rule':>13s} {'ticks<0':>7s}"]
        for r in rows:
            u, c, k = r[shell]["unfiltered"], r[shell]["causal"], r["cls"]
            L.append(f"{r['move']:20s} {r['n']:5d} {k.get('held', 0) + k.get('fallback', 0):4d} {k.get('projected', 0):4d} "
                     f"{k.get('no_safe_output', 0):4d} | {verdict(u):22s} {u['head_mm']:+7.2f} {u['rod_mm']:+6.2f} | "
                     + (f"{verdict(c):22s} {c['head_mm']:+7.2f} {c['rod_mm']:+6.2f} {c['head_rule']:+6.2f}/{c['rod']:+6.2f} "
                        f"{c['contact_ticks']:7d}" if c else "nothing sent"))
        hit = lambda key: [r["move"] for r in rows if verdict(r[shell][key]) != "ok"]  # noqa: E731
        un = sum((r[shell][k] or {}).get("unjudged", 0) for r in rows for k in ("unfiltered", "causal"))
        L.append(f"Contacts: unfiltered {len(hit('unfiltered'))}/{len(rows)}, causal {len(hit('causal'))}/{len(rows)} "
                 f"({', '.join(hit('causal')) or 'none'}). Ticks not judged: {un}.")
    return "\n".join(L)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--moves", nargs="*", help="only these moves; prints, writes nothing")
    ap.add_argument("--golden", help="also write the values the package's tests pin (JSON) to this file")
    a = ap.parse_args()
    from demo.live_core import RISKY, TYPICAL
    from demo.sweeps import NAMES

    names = a.moves or list(dict.fromkeys(RISKY + TYPICAL + LIBRARY + list(NAMES)))
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        rows = list(ex.map(job, names))
    text = table(rows)
    print(text)
    if not a.moves:
        (OUT / "causal_check.txt").write_text(text + "\n")
        (OUT / "causal_check.json").write_text(json.dumps(rows, indent=1) + "\n")
    if a.golden:  # the sweeps are not in the package
        keep = ("head_contact", "rod_contact", "head_rule", "rod")
        moves = {r["move"]: {k: r["pollen-fine"]["causal"][k] for k in keep} for r in rows if r["move"] not in NAMES}
        doc = dict(_doc="What SafePoseFilter sends for each move, judged by the study's Python: written by its "
                        "experiments/10_parity_safeshell/causal_check.py --golden.", geometry="pollen-fine", moves=moves)
        Path(a.golden).write_text(json.dumps(doc, indent=1) + "\n")


if __name__ == "__main__":
    main()
