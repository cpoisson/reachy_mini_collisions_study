"""Rerun the offline experiments and compare their outputs with the committed results.

    python -m experiments.reproduce --fast        # the fast set (also run in CI)
    python -m experiments.reproduce --all         # every offline step whose inputs are present
    python -m experiments.reproduce 04 06         # the steps of some experiments
    python -m experiments.reproduce --list        # the steps, their inputs and what is compared

The tracked files of the checkout (working tree) are copied into a temporary directory; the inputs that are not
in git (robot logs, shock recordings, the generated tables) are linked in when they exist, otherwise the steps
that need them are reported as skipped. Each step runs there, from the copy's root, then each of its outputs is
compared with the committed file:

* ``exact``: the same bytes;
* ``json``: the same JSON, numbers equal within ``rtol``/``atol`` (exact by default), the keys in ``ignore`` (timings,
  commit hashes) left out at any depth;
* ``text``: the same lines, numbers equal within ``rtol``/``atol``, the lines matching ``ignore`` left out and the
  timings matched by ``mask`` (group ``t``) blanked;
* ``npz``: the same arrays (numpy.allclose with ``rtol``/``atol``);
* figures and timing-only outputs are not compared (listed with the reason).

Nothing in the checkout is overwritten. Exit status 1 when an output differs or a step fails.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
E1, E2, E3, E4, E5, E6, E7, E8, E9, E10, E12 = (
    "experiments/01_envelopes", "experiments/02_convex_geometry", "experiments/03_lag_tracking",
    "experiments/04_filter_v1", "experiments/05_filter_v2", "experiments/06_rods",
    "experiments/07_trajectory_optimisation", "experiments/08_native_cost", "experiments/09_daemon_hook",
    "experiments/10_parity_safeshell", "experiments/12_guard_rate")
TABLES = f"{E1}/results/table_*.npz"
TRAJ = f"{E1}/results/trajectories.npz"
# inputs that are not in git, linked into the copy when present
UNTRACKED = ["logs", "data/shocks", "data/shocks_noimu", "data/labels_live.jsonl", TABLES, TRAJ]
TIMING = ["seconds", "build_s", "library_eval_s", "v2_seconds", "full_s", "full_shaping_s", "git", "study_commit"]
PY = [sys.executable]


def step(exp, name, cmd, outputs, *, fast=False, needs=(), timeout=1800, env=None, note="", stdout=None, mac_only=False):
    """``stdout``: the committed file that holds the step's printed report (an output dict, path relative to the
    root); the printed text is written there in the copy and compared like the other outputs. ``mac_only``: the
    committed outputs were made on macOS and differ on Linux in decisions near a boundary, not only in round-off;
    elsewhere the step runs (its exit status counts) but its outputs are not compared."""
    if stdout:
        outputs = outputs + [stdout]
    return dict(exp=exp, name=name, cmd=cmd, outputs=outputs, fast=fast, needs=list(needs), timeout=timeout,
                env=env or {}, note=note, stdout=stdout["path"] if stdout else None, mac_only=mac_only)


def j(path, **kw):
    return dict(path=path, mode="json", **kw)


def t(path, **kw):
    return dict(path=path, mode="text", **kw)


def z(path, **kw):
    return dict(path=path, mode="npz", **kw)


def skip(path, why):
    return dict(path=path, mode="skip", why=why)


STEPS = [
    # 01 envelopes ---------------------------------------------------------------------------------------
    step("01", "check_model", PY + [f"{E1}/check_model.py"], [], fast=True),
    step("01", "sensitivity", PY + [f"{E1}/sensitivity.py"], [j(f"{E1}/results/sensitivity.json", rtol=1e-9)], fast=True),
    step("01", "fit_plane 32", PY + [f"{E1}/fit_plane.py", "--n", "32"], [z(f"{E1}/results/plane_head32.npz", atol=1e-12)],
         fast=True),
    step("01", "fit_plane 70", PY + [f"{E1}/fit_plane.py", "--n", "70"], [z(f"{E1}/results/plane_head70.npz", atol=1e-12)],
         fast=True),
    step("01", "fit_proxy simple", PY + [f"{E1}/fit_proxy.py", "--model", "simple"],
         [z(f"{E1}/results/proxy_simple.npz")]),
    step("01", "fit_proxy mesh", PY + [f"{E1}/fit_proxy.py", "--model", "mesh"], [z(f"{E1}/results/proxy_mesh.npz")]),
    step("01", "tilt_cone", PY + [f"{E1}/tilt_cone.py"], [z(f"{E1}/results/tilt_cone.npz")], fast=True,
         stdout=t(f"{E1}/results/tilt_cone.txt")),
    step("01", "real_eval m3", PY + [f"{E1}/real_eval.py", "--margin", "3", "--mesh-delta", "0.34"], [j(f"{E1}/results/real_eval_m3.json")],
         needs=[TABLES], stdout=t(f"{E1}/results/real_eval_m3.txt")),
    step("01", "real_eval m5", PY + [f"{E1}/real_eval.py", "--margin", "5", "--mesh-delta", "0.34"],
         [j(f"{E1}/results/real_eval_m5.json")], needs=[TABLES], stdout=t(f"{E1}/results/real_eval_m5.txt")),
    step("01", "gestures_eval", PY + [f"{E1}/gestures_eval.py"], [j(f"{E1}/results/gestures.json")], needs=[TABLES],
         stdout=t(f"{E1}/results/gestures.txt")),
    step("01", "project_eval", PY + [f"{E1}/project_eval.py"], [], needs=[TABLES],
         stdout=t(f"{E1}/results/project_simple.txt")),
    step("01", "evaluate mesh", PY + [f"{E1}/evaluate.py", "--model", "mesh", "--margin", "5", "--only", "x-y-z",
                                      "--table", f"{E1}/results/table_mesh_x-y-z-roll-pitch-yaw_8-20-2.5-2.5-2.5-10.npz"],
         [j(f"{E1}/results/accuracy_mesh_m5_x-y-z.json"), j(f"{E1}/results/suspects_mesh_m5_x-y-z.json")],
         needs=[TABLES, TRAJ], stdout=t(f"{E1}/results/evaluate_mesh_m5.txt")),
    step("01", "evaluate simple", PY + [f"{E1}/evaluate.py", "--model", "simple", "--margin", "3", "--only", "x-y-z",
                                        "--table", f"{E1}/results/table_simple_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz"],
         [j(f"{E1}/results/accuracy_simple_m3_x-y-z.json")], needs=[TABLES, TRAJ]),
    step("01", "tilt_cone_v2", PY + [f"{E1}/tilt_cone_v2.py"],
         [j(f"{E1}/results/tilt_cone_v2.json", ignore=["us", "mac_us"]),
          t(f"{E1}/results/tilt_cone_v2.txt", mask=[r"\((?P<t>\d+)s\)", r"^\S+\s+\d+\s+(?P<t>[\d.]+) \|"])],
         needs=[TRAJ]),
    step("01", "plane_eval", PY + [f"{E1}/plane_eval.py", "--margin", "5"],
         [j(f"{E1}/results/plane_eval_m5.json", ignore=["mac_us"])], needs=[TABLES, TRAJ],
         stdout=t(f"{E1}/results/plane_eval_m5.txt", ignore=[r"µs|us\b"])),
    step("01", "bench", PY + [f"{E1}/bench.py", "--json", f"{E1}/results/bench_mac.json"],
         [skip(f"{E1}/results/bench_mac.json", "timings")], needs=[TABLES, TRAJ], env={"OMP_NUM_THREADS": "1"}),
    # 02 convex geometry ---------------------------------------------------------------------------------
    step("02", "fit coarse", PY + [f"{E2}/fit.py", "--json", f"{E2}/results/fit_coarse.json"],
         [j(f"{E2}/results/fit_coarse.json", rtol=1e-9, atol=1e-9), z(f"{E2}/results/fit_coarse_gap.npz")],
         stdout=t(f"{E2}/results/fit_coarse.txt", ignore=[r"RuntimeWarning", r"^  zb = P @"])),
    step("02", "fit refined60", PY + [f"{E2}/fit.py", "--shell", "assets/meshes/shell_rim_60", "--head", "hull",
                                      "--json", f"{E2}/results/fit_refined60_hull.json"],
         [j(f"{E2}/results/fit_refined60_hull.json", rtol=1e-9, atol=1e-9),
          z(f"{E2}/results/fit_refined60_hull_gap.npz")], stdout=t(f"{E2}/results/fit_refined60_hull.txt", ignore=[r"RuntimeWarning", r"^  zb = P @"],
                                                          mask=[r"shell model: (?P<t>\S+)"])),
    step("02", "seams", PY + [f"{E2}/seams.py"], [], fast=True, stdout=t(f"{E2}/results/seams.txt")),
    step("02", "eval_refined", PY + [f"{E2}/eval_refined.py"],
         [j(f"{E2}/results/eval_refined.json", ignore=["library_eval_s", "mac_us*"])],
         needs=[TRAJ], stdout=t(f"{E2}/results/eval_refined.txt", ignore=[r"Mac cost", r"µs"])),
    step("02", "deep_sleep", PY + [f"{E2}/deep_sleep.py"], [j("assets/meshes/deep_sleep/mini_deep_sleep_deepest.json")],
         needs=[TRAJ], stdout=t(f"{E2}/results/deep_sleep.txt")),
    step("02", "sdf_eval", PY + [f"{E2}/sdf_eval.py"], [j(f"{E2}/results/sdf_eval.json", ignore=TIMING + ["mac_us"])],
         needs=[TRAJ], stdout=t(f"{E2}/results/sdf_eval.txt", ignore=[r"Mac cost", r"µs"], mask=[r"built in (?P<t>\d+) s"])),
    step("02", "rim60 probes", PY + [f"{E2}/make_rim60_probes.py"], [j("reachy_collision/data/rim60_reference.json", atol=1.5e-4)],
         fast=True),
    # 03 lag tracking ------------------------------------------------------------------------------------
    step("03", "overshoot_model", PY + [f"{E3}/overshoot_model.py"], [j(f"{E3}/results/overshoot_model.json")],
         needs=["logs"]),
    step("03", "tracking_model", PY + [f"{E3}/tracking_model.py"],
         [j(f"{E3}/results/tracking_model.json"), j(f"{E3}/results/tracking_model_cv.json"),
          t(f"{E3}/results/tracking_model_cv.txt")], needs=["logs"]),
    step("03", "prediction_gap", PY + [f"{E3}/prediction_gap.py"],
         [j(f"{E3}/results/prediction_gap.json"), t(f"{E3}/results/prediction_gap.txt")], needs=["logs"]),
    # 04 filter v1 ---------------------------------------------------------------------------------------
    step("04", "filter_b2a m5", PY + [f"{E4}/filter_b2a.py", "--margin", "5"],
         [j(f"{E4}/results/filter_b2a_m5.json", ignore=["cost_us", "seconds"]),
          t(f"{E4}/results/filter_b2a_m5.txt", ignore=[r"moves in [\d.]+ s", r"^\w+\s+n\s+\d+\s+p50"])]),
    step("04", "filter_b2a m8", PY + [f"{E4}/filter_b2a.py", "--margin", "8"],
         [j(f"{E4}/results/filter_b2a_m8.json", ignore=["cost_us", "seconds"]),
          t(f"{E4}/results/filter_b2a_m8.txt", ignore=[r"moves in [\d.]+ s", r"^\w+\s+n\s+\d+\s+p50"])]),
    step("04", "filter_b2a rim60 m3", PY + [f"{E4}/filter_b2a.py", "--geometry", "rim60", "--margin", "3"],
         [j(f"{E4}/results/filter_b2a_rim60_m3.json", ignore=["cost_us", "seconds"]),
          t(f"{E4}/results/filter_b2a_rim60_m3.txt", ignore=[r"moves in [\d.]+ s", r"^\w+\s+n\s+\d+\s+p50"])]),
    step("04", "export_s0", PY + [f"{E4}/export_s0.py", "--margin", "8"],
         [j(f"demo/s0/{m}.{k}.json", ignore=["git"]) for m in ("dying1", "fear1", "lonely1") for k in
          ("requested", "filtered")] + [t("demo/s0/summary.txt", mask=[r"code (?P<t>.*)$"])], fast=True,
         mac_only=True),
    # 05 filter v2 ---------------------------------------------------------------------------------------
    step("05", "v2_eval", PY + [f"{E5}/v2_eval.py", "--labelled", "--library"],
         [j(f"{E5}/results/filter_v2_eval_all.json", ignore=TIMING),
          t(f"{E5}/results/filter_v2_eval.txt", ignore=[r"\d+(\.\d+)? s\b", r"µs"])], timeout=3600),
    step("05", "v2_calibrate", PY + [f"{E5}/v2_calibrate.py"], [j(f"{E5}/results/v2_calibration.json")],
         needs=["logs"]),
    step("05", "head_rule_calibrate", PY + [f"{E5}/head_rule_calibrate.py"],
         [j(f"{E5}/results/head_rule.json"), t(f"{E5}/results/head_rule.txt")], needs=["logs"]),
    # 06 rods --------------------------------------------------------------------------------------------
    step("06", "analyze_shocks", PY + [f"{E6}/analyze_shocks.py"], [j(f"{E6}/results/shocks.json")],
         needs=["data/shocks", "logs"]),
    step("06", "rods_eval", PY + [f"{E6}/rods_eval.py"],
         [j(f"{E6}/results/stewart_rods.json", ignore=TIMING + ["us_per_pose"]),
          t(f"{E6}/results/stewart_rods.txt", ignore=[r"µs|us/pose|\d+(\.\d+)? s\b"])], needs=["logs"], timeout=3600),
    step("06", "rod_lip_eval", PY + [f"{E6}/rod_lip_eval.py"],
         [j(f"{E6}/results/rod_lip_eval.json", ignore=["us", "us_per_pose"]),
          t(f"{E6}/results/rod_lip_eval.txt", ignore=[r"µs"])], needs=["logs"]),
    step("06", "rod_recalibrate", PY + [f"{E6}/rod_recalibrate.py"],
         [j(f"{E6}/results/rod_recalibration.json"), t(f"{E6}/results/rod_recalibration.txt")], needs=["logs"]),
    step("06", "lip_check", PY + [f"{E6}/lip_check.py"],
         [j(f"{E6}/results/lip_check/summary.json", rtol=1e-9, atol=1e-9),
          t(f"{E6}/results/lip_check/innermost.csv"),
          skip(f"{E6}/results/lip_check/sections_1to1.pdf", "figure")], fast=True),
    step("06", "lip_model_eval", PY + [f"{E6}/lip_model_eval.py", "fit", "cascade", "filter"],
         [j(f"{E6}/results/lip_model/lip_model_eval.json", ignore=TIMING + ["cost"], rtol=1e-6, atol=1e-6),
          t(f"{E6}/results/lip_model/lip_model_eval.txt", rtol=1e-6, atol=1e-6,
            ignore=[r"^Cost|^  (allowed|bisected|held|ordinary|projected|shaped) |rod test per call"],
            mask=[r"^## \w+ \((?P<t>\d+) s\)"]),
          skip(f"{E6}/results/lip_model/sections_model.png", "figure"),
          skip(f"{E6}/results/lip_model/sections_model_top.png", "figure")], timeout=3600,
         note="made on Linux; on macOS the filter part may take a few decisions near a boundary differently"),
    step("06", "rod_retest", PY + [f"{E6}/rod_retest.py"], [j(f"{E6}/results/rod_retest.json")], needs=["logs"]),
    # 07 trajectory optimisation -------------------------------------------------------------------------
    step("07", "optimize dying1", PY + [f"{E7}/optimize_trajectory.py", "dying1"],
         [j(f"{E7}/results/optimisation_dying1.json", ignore=TIMING, rtol=1e-6, atol=1e-6),
          z(f"{E7}/results/optimisation_dying1.npz", rtol=1e-6, atol=1e-6),
          j("demo/s0/dying1.optimized.json", ignore=TIMING, rtol=1e-6, atol=1e-6),
          skip(f"{E7}/results/optimisation_dying1.png", "figure")], timeout=1200),
    # 08 native cost -------------------------------------------------------------------------------------
    step("08", "filter_parity", PY + [f"{E8}/filter_parity.py"], [t(f"{E8}/results/filter_parity_mac.txt")],
         fast=True, mac_only=True),
    step("08", "cascade_check", PY + [f"{E8}/cascade_check.py"], [t(f"{E8}/results/v2_cascade_check.txt", atol=1e-12)],
         timeout=3600),
    step("08", "v2_eval native", PY + [f"{E8}/v2_eval.py"],
         [j(f"{E8}/results/v2_native_eval.json", ignore=TIMING + ["cost", "us"]),
          skip(f"{E8}/results/v2_native_eval.txt", "cost tables (timings)")]),
    # 12 guard rate: the tables from the committed runs (the runs themselves need SafeShell, see its README) ------
    step("12", "rate report", PY + [f"{E12}/report.py"],
         [t(f"{E12}/results/summary.md"), j(f"{E12}/results/summary.json")]),
    step("12", "elapsed report", PY + [f"{E12}/elapsed_report.py"],
         [t(f"{E12}/results/elapsed/summary.md"), j(f"{E12}/results/elapsed/summary.json")]),
]


# ------------------------------------------------------------------------------------------ comparison
NUM = re.compile(r"[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?")


def close(a, b, rtol, atol):
    return a == b or (math.isfinite(a) and math.isfinite(b) and abs(a - b) <= atol + rtol * abs(b))


def diff_json(a, b, ign, rtol, atol, path="$"):
    """The first difference between two JSON values, or None."""
    if isinstance(a, dict) and isinstance(b, dict):
        skip_ = {k for k in set(a) | set(b) if k in ign or any(i.endswith("*") and k.startswith(i[:-1]) for i in ign)}
        ka, kb = set(a) - skip_, set(b) - skip_
        if ka != kb:
            return f"{path}: keys {sorted(ka ^ kb)[:5]}"
        for k in sorted(ka):
            d = diff_json(a[k], b[k], ign, rtol, atol, f"{path}.{k}")
            if d:
                return d
        return None
    if isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            return f"{path}: length {len(a)} vs {len(b)}"
        for i, (x, y) in enumerate(zip(a, b)):
            d = diff_json(x, y, ign, rtol, atol, f"{path}[{i}]")
            if d:
                return d
        return None
    if isinstance(a, bool) or isinstance(b, bool) or not isinstance(a, (int, float)) or not isinstance(b, (int, float)):
        return None if a == b else f"{path}: {str(a)[:60]!r} vs {str(b)[:60]!r}"
    return None if close(float(a), float(b), rtol, atol) else f"{path}: {a} vs {b}"


def diff_text(a, b, ignore, rtol, atol, mask=()):
    pat = [re.compile(p) for p in ignore]
    msk = [re.compile(p) for p in mask]

    def masked(line):
        for p in msk:  # blank the group named t (a timing inside a result line)
            line = p.sub(lambda m: m.group(0)[:m.start("t") - m.start()] + "#" + m.group(0)[m.end("t") - m.start():], line)
        return line

    la = [masked(x) for x in a.splitlines() if not any(p.search(x) for p in pat)]
    lb = [masked(x) for x in b.splitlines() if not any(p.search(x) for p in pat)]
    if len(la) != len(lb):
        return f"{len(la)} vs {len(lb)} compared lines"
    for i, (x, y) in enumerate(zip(la, lb)):
        if x == y:
            continue
        nx, ny = NUM.findall(x), NUM.findall(y)
        if NUM.sub("#", x) == NUM.sub("#", y) and len(nx) == len(ny) and \
                all(close(float(p), float(q), rtol, atol) for p, q in zip(nx, ny)):
            continue
        return f"line {i + 1}: {x[:90]!r} vs {y[:90]!r}"
    return None


def compare(out, new: Path, old: Path):
    mode, rtol, atol = out["mode"], out.get("rtol", 0.0), out.get("atol", 0.0)
    if mode == "skip":
        return "skipped", out["why"]
    if not new.exists():
        return "missing", "not written"
    if not old.exists():
        return "new", "no committed file"
    if mode == "exact":
        return ("same", "") if new.read_bytes() == old.read_bytes() else ("differs", "bytes")
    if mode == "json":
        d = diff_json(json.loads(new.read_text()), json.loads(old.read_text()), set(out.get("ignore", [])), rtol, atol)
    elif mode == "text":
        d = diff_text(new.read_text(), old.read_text(), out.get("ignore", []), rtol, atol, out.get("mask", []))
    elif mode == "npz":
        import numpy as np

        a, b = np.load(new, allow_pickle=True), np.load(old, allow_pickle=True)
        d = None
        if sorted(a.files) != sorted(b.files):
            d = f"arrays {sorted(set(a.files) ^ set(b.files))}"
        for k in sorted(a.files):
            if d:
                break
            x, y = a[k], b[k]
            if x.shape != y.shape:
                d = f"{k}: shape {x.shape} vs {y.shape}"
            elif x.dtype.kind in "fc" and not np.allclose(x, y, rtol=rtol, atol=atol, equal_nan=True):
                d = f"{k}: max |diff| {np.nanmax(np.abs(x - y)):.3g}"
            elif x.dtype.kind not in "fc" and not np.array_equal(x, y):
                d = f"{k}: differs"
    else:
        raise ValueError(mode)
    tol = f" (rtol {rtol:g}, atol {atol:g})" if rtol or atol else ""
    return ("differs", d) if d else ("same", f"{mode}{tol}")


# ------------------------------------------------------------------------------------------ runner
def tracked_copy(dst: Path):
    files = subprocess.run(["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"], cwd=ROOT, capture_output=True, check=True).stdout.split(b"\0")
    for f in files:
        rel = f.decode()
        if not rel or rel.startswith(("presentation/", "docs/")):
            continue
        src = ROOT / rel
        if src.is_file():
            (dst / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst / rel)
    for pattern in UNTRACKED:
        for src in ROOT.glob(pattern):
            (dst / src.relative_to(ROOT)).parent.mkdir(parents=True, exist_ok=True)
            if not (dst / src.relative_to(ROOT)).exists():
                os.symlink(src, dst / src.relative_to(ROOT))


def present(pattern):
    return any(ROOT.glob(pattern))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("experiments", nargs="*", help="experiment numbers (01 .. 10)")
    g = ap.add_mutually_exclusive_group()
    g.add_argument("--fast", action="store_true", help="the fast set (CI)")
    g.add_argument("--all", action="store_true", help="every step")
    ap.add_argument("--list", action="store_true", help="list the steps and exit")
    ap.add_argument("--keep", action="store_true", help="keep the temporary directory")
    ap.add_argument("--step", action="append", default=[], help="only the steps whose name contains this")
    a = ap.parse_args(argv)
    if a.all:
        sel = list(STEPS)
    elif a.experiments:
        sel = [s for s in STEPS if s["exp"] in [e.zfill(2) for e in a.experiments]]
    elif a.step:
        sel = list(STEPS)
    else:  # --fast, the default
        sel = [s for s in STEPS if s["fast"]]
    if a.step:
        sel = [s for s in sel if any(k in s["name"] for k in a.step)]
    if a.list:
        for s in STEPS:
            outs = ", ".join(f"{Path(o['path']).name} ({o['mode']})" for o in s["outputs"]) or "exit status only"
            needs = f"; needs {', '.join(s['needs'])}" if s["needs"] else ""
            print(f"{s['exp']} {s['name']:22s} {'fast' if s['fast'] else 'slow'}{needs}: {outs}")
        return 0
    tmp = Path(tempfile.mkdtemp(prefix="reproduce-"))
    print(f"copy of the checkout: {tmp}")
    tracked_copy(tmp)
    env = dict(os.environ, HF_HUB_OFFLINE="1", PYTHONPATH=str(tmp), OMP_NUM_THREADS=os.environ.get("OMP_NUM_THREADS", ""))
    env.pop("OMP_NUM_THREADS") if not env["OMP_NUM_THREADS"] else None
    bad, rows = 0, []
    for s in sel:
        missing = [n for n in s["needs"] if not present(n)]
        if missing:
            rows.append((s, "skipped", f"inputs not present: {', '.join(missing)}", 0.0))
            print(f"[{s['exp']}] {s['name']}: skipped (inputs not present: {', '.join(missing)})")
            continue
        t0 = time.time()
        r = subprocess.run(s["cmd"], cwd=tmp, env={**env, **s["env"]}, capture_output=True, text=True,
                           timeout=s["timeout"])
        dt = time.time() - t0
        if s["stdout"]:
            (tmp / s["stdout"]).write_text(r.stdout)
        if r.returncode != 0:
            bad += 1
            tail = (r.stderr or r.stdout).strip().splitlines()[-3:]
            print(f"[{s['exp']}] {s['name']}: FAILED in {dt:.0f} s\n    " + "\n    ".join(tail))
            rows.append((s, "failed", tail[-1] if tail else "", dt))
            continue
        verdicts = []
        for o in s["outputs"]:
            if s["mac_only"] and sys.platform != "darwin":
                o = skip(o["path"], "committed from macOS, compared there only")
            v, why = compare(o, tmp / o["path"], ROOT / o["path"])
            bad += v in ("differs", "missing")
            verdicts.append(v)
            print(f"[{s['exp']}] {s['name']}: {o['path']}: {v} {('(' + why + ')') if why else ''}")
        if not s["outputs"]:
            print(f"[{s['exp']}] {s['name']}: ran ({s['note'] or 'exit status only'})")
        rows.append((s, ",".join(sorted(set(verdicts))) or "ran", "", dt))
        print(f"[{s['exp']}] {s['name']}: {dt:.0f} s")
    print("\nsummary")
    for s, v, why, dt in rows:
        print(f"  {s['exp']} {s['name']:22s} {v:10s} {dt:6.0f} s {why}")
    if a.keep:
        print(f"kept {tmp}")
    else:
        shutil.rmtree(tmp, ignore_errors=True)
    print("FAILED" if bad else "OK")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
