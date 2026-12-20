"""Native filter v2, full mode (look-ahead) against the Python filter v2: per-tick classes, outputs and
predicted-contact verdicts on the 25 moves of the live UI's simple page and a library sample.

    HF_HUB_OFFLINE=1 python experiments/08_native_cost/v2_parity.py            # writes results/v2_parity_mac.txt
"""
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", "experiments", "shared")]

from demo.live_core import RISKY, TYPICAL  # noqa: E402

LIBRARY = ["proud3", "relief1", "irritated1", "scared1", "sad2", "furious1", "enthusiastic2", "calming1",
           "jackson_square", "grid_snap", "neck_recoil", "dizzy_spin", "chicken_peck", "toc-toc-toc", "wake-mini-up"]
TOL_MM, TOL_DEG = 0.1, 0.1


def verdict(nf, cfg, body_poses):
    """(head contact, rod contact, min head slack, min rod criterion) of the predicted measured poses."""
    from reachy_collision.filter_v2 import (ROD_CONTACT_CAP_MM, ROD_CONTACT_STATIC_MM, ROD_CONTACT_TAU_S,
                                            ROD_CONTACT_VCAP_MM_S)

    p = nf.predict_move(np.asarray(body_poses, float))
    need = ROD_CONTACT_STATIC_MM + np.minimum(ROD_CONTACT_TAU_S * np.maximum(p["rod_v"] - ROD_CONTACT_VCAP_MM_S, 0),
                                              ROD_CONTACT_CAP_MM)
    rod = float(np.nanmin(np.min(p["rod_c"] - need, axis=1)))
    hs = float(np.nanmin(p["head_slack"]))
    return hs < -cfg.head_target_mm + 0.1, rod < 0, hs, rod


def job(name):
    from glue import build_v2
    from reachy_collision.filter_v2 import FilterV2, V2Config, filter_move
    from reachy_collision.frames import pose_delta
    from reachy_collision.moves import load_move

    m = load_move(name)
    t = time.perf_counter()
    f, py = filter_move(m)
    t_py = time.perf_counter() - t
    cfg = V2Config(rate_hz=f.cfg.rate_hz)
    nf = build_v2(cfg)
    t = time.perf_counter()
    r = nf.run(np.asarray(m.head, float), [float(x) for x in m.body_yaw], m.name)
    t_nat = time.perf_counter() - t
    dl = da = db = 0.0
    first, bad = None, 0
    for k, a in enumerate(py):
        l, g = pose_delta(a.pose, r["pose"][k])
        dl, da = max(dl, l * 1e3), max(da, math.degrees(g))
        db = max(db, math.degrees(abs(a.body_yaw - r["body_yaw"][k])))
        if a.cls != r["cls"][k] or l * 1e3 > TOL_MM or math.degrees(g) > TOL_DEG:
            bad += 1
            if first is None:
                first = (k, a.cls, r["cls"][k], a.slack_mm, float(r["slack_mm"][k]))
    v_py = verdict(nf, cfg, [a.body_pose for a in py])
    v_nat = verdict(nf, cfg, r["body_pose"])
    sens = None
    if bad:  # the Python filter against itself with the request moved by 1 nm: its own sensitivity
        heads = np.array(m.head, float)
        heads[:, 0, 3] += 1e-9
        py2 = FilterV2(cfg).run(heads, m.body_yaw, m.name)
        s_mm = max(pose_delta(a.pose, b.pose)[0] * 1e3 for a, b in zip(py, py2))
        s_deg = max(math.degrees(pose_delta(a.pose, b.pose)[1]) for a, b in zip(py, py2))
        s_off = sum(a.cls != b.cls or pose_delta(a.pose, b.pose)[0] * 1e3 > TOL_MM
                    or math.degrees(pose_delta(a.pose, b.pose)[1]) > TOL_DEG for a, b in zip(py, py2))
        sens = (s_mm, s_deg, s_off)
    return dict(move=name, n=len(py), max_mm=dl, max_deg=da, max_by_deg=db, ticks_off=bad, first=first,
                verdict_py=v_py, verdict_nat=v_nat, t_py=t_py, t_nat=t_nat, shaping_s=r["shaping_s"], sens=sens)


def main():
    names = list(dict.fromkeys(RISKY + TYPICAL + LIBRARY))
    with ProcessPoolExecutor(min(10, os.cpu_count() or 1)) as ex:
        rows = list(ex.map(job, names))
    lines = ["Native filter v2 (full, look-ahead) vs Python filter v2, rim60 + exact head hull, same parameter file.",
             f"ticks off: class differs or output > {TOL_MM} mm / {TOL_DEG} deg; verdict: predicted head / rod contact "
             "of each output (native predict_move on both), min predicted head slack / rod criterion [mm].", ""]
    for r in rows:
        vp, vn = r["verdict_py"], r["verdict_nat"]
        same = vp[:2] == vn[:2]
        lines.append(f"{r['move']:20s} {r['n']:5d} ticks  max {r['max_mm']:7.4f} mm {r['max_deg']:7.4f} deg  ticks off "
                     f"{r['ticks_off']:4d}  verdict {'same' if same else 'DIFF'} (py {vp[2]:+.2f}/{vp[3]:+.2f}, native "
                     f"{vn[2]:+.2f}/{vn[3]:+.2f})  time py {r['t_py']:5.1f} s native {r['t_nat']:5.2f} s"
                     + (f"  first off: tick {r['first'][0]} {r['first'][1]}->{r['first'][2]} slack "
                        f"{r['first'][3]:+.3f}/{r['first'][4]:+.3f}" if r["first"] else "")
                     + (f"  | Python vs Python with the request moved 1 nm: max {r['sens'][0]:.3f} mm {r['sens'][1]:.3f} deg, "
                        f"ticks off {r['sens'][2]}" if r["sens"] else ""))
    ok = [r for r in rows if r["ticks_off"] == 0]
    lines += ["", "A move off tolerance is explained when the Python filter itself moves by as much under a 1 nm change of",
              "its input: the shaping and the gate amplify round-off there (a boundary decision flips, or the rod",
              "projection is ill-conditioned), so the native and Python outputs are equally valid.",
              f"{len(ok)}/{len(rows)} moves identical within tolerance; verdicts identical on "
              f"{sum(r['verdict_py'][:2] == r['verdict_nat'][:2] for r in rows)}/{len(rows)}; "
              f"time py {sum(r['t_py'] for r in rows):.0f} s, native {sum(r['t_nat'] for r in rows):.1f} s"]
    text = "\n".join(lines)
    print(text)
    open(os.path.join(HERE, "results", "v2_parity_mac.txt"), "w").write(text + "\n")


if __name__ == "__main__":
    main()
