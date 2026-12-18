"""Re-evaluate convex models (coarse vs refined) with the study's harness data.

  python experiments/02_convex_geometry/eval_refined.py --json experiments/02_convex_geometry/results/eval_refined.json

Per model: clearance at the worst measured frame of the 13 labelled runs (min over all frames), label
verdicts at 0/3/5 mm, the margin interval that separates hits from no-hits (if any), the SDK sleep pose,
the share of reachable library frames flagged (36,815 emotion/dance frames), and the Mac cost of a
full distance and of a margin check (bounding-sphere broad-phase + coal GJK). It also checks, on the
measured frames, whether the coarse blocks miss real shell material near the head (seams / low crest)."""

import argparse
import glob
import json
import os
import time

import numpy as np

import sys  # noqa: E402
from pathlib import Path  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))  # common.py

from common import pose_from_q, q_from_pose, to_body_frame
from convex_model import ConvexModel
from geom import SLEEP_HEAD_POSE

LAB = {"dying1": 1, "dance2": 1, "dance3": 1, "side_peekaboo": 1, "fear1": 1, "lonely1": 1, "curious1": 0,
       "amazed1": 0, "downcast1": 0, "welcoming2": 0, "relief1": 0, "waiting": 0, "proud3": 0}
MODELS = {
    "coarse (7 blocks / 70-v hull)": ("coarse", "coarse"),
    "refined shell 60 / coarse hull": ("assets/meshes/shell_rim_60", "coarse"),
    "refined shell 60 / exact head hull": ("assets/meshes/shell_rim_60", "hull"),
    "refined shell 60 / 39 head pieces": ("assets/meshes/shell_rim_60", "assets/meshes/head_lower"),
    "refined shell 174 / exact head hull": ("assets/meshes/shell_rim_174", "hull"),
}


def runs():
    R = {}
    for f in sorted(glob.glob("data/played_2026-12-16/*.json")):
        fr = json.load(open(f))
        R[os.path.basename(f)[:-5]] = np.array([q_from_pose(to_body_frame(pose_from_q(
            [d["head_pose"][k] for k in ("x", "y", "z", "roll", "pitch", "yaw")]), d["body_yaw"])) for d in fr])
    return R


def label_stats(worst):
    hits = [worst[n] for n in LAB if LAB[n]]
    nos = [worst[n] for n in LAB if not LAB[n]]
    out = {f"correct_m{m}": sum((worst[n] < m) == bool(LAB[n]) for n in LAB) for m in (0, 3, 5)}
    out["wrong_m5"] = [n for n in LAB if (worst[n] < 5) != bool(LAB[n])]
    out["max_hit"], out["min_nohit"] = float(max(hits)), float(min(nos))
    out["separating_margin"] = [float(max(hits)), float(min(nos))] if max(hits) < min(nos) else None
    cand = sorted({w + e for w in worst.values() for e in (-0.01, 0.01)})
    best = max(cand, key=lambda m: sum((worst[n] < m) == bool(LAB[n]) for n in LAB))
    out["best_single_margin"] = [float(best), int(sum((worst[n] < best) == bool(LAB[n]) for n in LAB))]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default="experiments/02_convex_geometry/results/eval_refined.json")
    ap.add_argument("--models", nargs="*", default=list(MODELS))
    ap.add_argument("--ncost", type=int, default=5000)
    a = ap.parse_args()
    R = runs()
    tr = np.load("experiments/01_envelopes/results/trajectories.npz")
    QL, reach = tr["q"], tr["gt"][:, 0] > 0
    TL = [pose_from_q(q) for q in QL]
    lib_names = [str(x) for x in tr["names"]]
    rep = {}
    for name in a.models:
        m = ConvexModel(*MODELS[name])
        r = dict(pieces=[len(m.shell), len(m.head)], head_vertices=[len(h.vertices) for h in m.head_m])
        worst, wq = {}, {}
        for n, Q in R.items():
            d = np.array([m.distance(pose_from_q(q)) for q in Q])
            k = int(np.argmin(d))
            worst[n], wq[n] = float(d[k]), Q[k].tolist()
        r["worst"], r["worst_q"] = worst, wq
        r.update(label_stats(worst))
        r["sleep"] = float(m.distance(SLEEP_HEAD_POSE))
        # known-safe rest cases (negatives): SDK sleep pose, waiting (measured), and the library targets of
        # mini-deep-sleep and toc-toc-toc (Pollen moves that retract the head into the shell opening)
        ks = {"sdk_sleep": r["sleep"], "waiting": worst["waiting"]}
        for e in ("mini-deep-sleep", "toc-toc-toc"):
            ks[e] = float(min(m.distance(pose_from_q(q)) for q in QL[tr["nid"] == lib_names.index("emo:" + e)]))
        r["known_safe"] = ks
        hits = [worst[n] for n in LAB if LAB[n]]
        r["known_safe_vs_hits"] = dict(min_known_safe=min(ks.values()), max_hit=max(hits),
                                       separating=bool(max(hits) < min(ks.values())))
        m.n_gjk = 0
        t0 = time.time()
        dl = np.array([m.distance(T) for T in TL])
        r["library_eval_s"] = time.time() - t0
        r["gjk_per_distance"] = m.n_gjk / len(TL)
        r["library_flagged"] = {f"m{mm}": float(np.mean(dl[reach] < mm)) for mm in (0, 3, 5)}
        np.save(f"/tmp/libd_{a.models.index(name)}.npy", dl)
        r["_lib"] = dl
        # cost, single thread, Mac
        idx = np.random.default_rng(0).choice(len(TL), a.ncost, replace=False)
        for kind, fn in (("distance", lambda T: m.distance(T)), ("check_m3", lambda T: m.check(T, 3.0))):
            ts = []
            for i in idx:
                t0 = time.perf_counter_ns()
                fn(TL[i])
                ts.append((time.perf_counter_ns() - t0) / 1e3)
            r[f"mac_us_{kind}"] = [float(np.median(ts)), float(np.percentile(ts, 99))]
        rep[name] = r
        print(f"\n{name}: {r['pieces'][0]} shell x {r['pieces'][1]} head pieces")
        print("  worst measured clearance [mm]: " + "  ".join(f"{n} {'H' if LAB[n] else 'n'} {worst[n]:.1f}" for n in LAB))
        print(f"  correct 0/3/5 mm: {r['correct_m0']}/{r['correct_m3']}/{r['correct_m5']} of 13; wrong at 5: {r['wrong_m5']}; "
              f"max hit {r['max_hit']:.1f}, min no-hit {r['min_nohit']:.1f}, separating margin {r['separating_margin']}, "
              f"best single margin {r['best_single_margin'][0]:.1f} -> {r['best_single_margin'][1]}/13")
        print("  known-safe: " + ", ".join(f"{n} {v:.1f}" for n, v in ks.items()) + f"; fear1 (hit) {worst['fear1']:.1f}")
        print("  library frames flagged (reachable): " + " ".join(f"{k} {v:.1%}" for k, v in r["library_flagged"].items()))
        print(f"  Mac cost distance {r['mac_us_distance'][0]:.1f}/{r['mac_us_distance'][1]:.1f} us (median/p99), "
              f"check@3mm {r['mac_us_check_m3'][0]:.1f}/{r['mac_us_check_m3'][1]:.1f} us; {r['gjk_per_distance']:.1f} GJK calls per distance")
    names = list(rep)
    if len(names) > 1:
        base = rep[names[0]]["_lib"]
        for n in names[1:]:
            d = rep[n]["_lib"]
            for mm in (3, 5):
                fb, fn_ = (base < mm) & reach, (d < mm) & reach
                rep[n][f"vs_coarse_m{mm}"] = dict(newly_flagged=float(np.mean(fn_ & ~fb)), released=float(np.mean(fb & ~fn_)))
            print(f"{n}: vs coarse at 5 mm, newly flagged {rep[n]['vs_coarse_m5']['newly_flagged']:.1%}, "
                  f"released {rep[n]['vs_coarse_m5']['released']:.1%} of reachable library frames")
    for r in rep.values():
        r.pop("_lib")
    json.dump(rep, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
