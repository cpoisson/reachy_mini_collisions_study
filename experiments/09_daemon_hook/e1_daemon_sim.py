"""E1: run the patched reachy_mini daemon in mockup simulation with the safeshell pose filter, and measure.

Needs a reachy_mini checkout with ``experiments/09_daemon_hook/upstream/daemon_pose_filter_hook.patch`` applied and installed in the
current environment, plus ``reachy_collision_native`` (experiments/08_native_cost/). Nothing here talks to a robot: the daemon
runs with ``--mockup-sim --no-media`` on a private port, with mDNS registration disabled, telemetry off and
a throwaway HOME (so no startup app and no user config are used).

    python experiments/09_daemon_hook/e1_daemon_sim.py run --out experiments/09_daemon_hook/results/e1_daemon_sim     # off, log, enforce in turn
    python experiments/09_daemon_hook/e1_daemon_sim.py run --filter v2-causal --out experiments/09_daemon_hook/results/e1_daemon_sim_v2causal
    python experiments/09_daemon_hook/e1_daemon_sim.py run --filter v2-causal --pipeline --out experiments/09_daemon_hook/results/e1_daemon_sim_v2pipelined
    python experiments/09_daemon_hook/e1_daemon_sim.py report experiments/09_daemon_hook/results/e1_daemon_sim        # rebuild the text report

``--filter`` picks the factory of reachy_collision.daemon_hook.FACTORIES: "v1" (make_filter, pollen-coarse
5 mm, the default) or "v2-causal" (make_filter_v2_causal: rim60 + exact head hull, rods, lag-model
prediction); ``--pipeline`` sets SAFESHELL_PIPELINE=1 (v2-causal on a worker thread, one tick behind). The
report measures clearances with the filter's own geometry, and for v2 also the predicted
measured pose (lag model) of the hook input and of what IK received.

Each run plays the same scenario (``SCENARIO``):

1. ``stream``: a set_target stream at 50 Hz over the SDK WebSocket (a lateral roll sweep, head lowered);
2. ``stream+offsets``: the same stream with speech-wobble offsets sent through the daemon's own
   ``set_speech_offsets`` command, and a synthetic face-tracking aim injected into the backend
   (``_tracking_aim``, weight 0.5): the mockup backend has no camera, so tracking cannot run by itself;
3. ``dying1+wobble``: the emotions-library move through the recorded-move REST endpoint, with a constant
   speech offset;
4. ``idle``: a constant target (steady-state timing).

Instrumentation lives in the daemon process (``launch`` sub-command, monkeypatches only): the time of every
control-loop iteration, every IK call of the control loop (target pose, IK input pose, body yaw, joints) and
the hook's own per-tick records.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
PORT = 8123
DATASET = "pollen-robotics/reachy-mini-emotions-library"
PHASES = ("settle", "stream", "stream+offsets", "dying1+wobble", "idle")
TRACKING_AIM = (10.0, 20.0, 0.5)  # pitch [deg], yaw [deg], weight


# --------------------------------------------------------------------------- daemon side (instrumented)

def launch(ctrl: Path, daemon_argv: list[str]) -> None:
    from reachy_mini.daemon.app import main as daemon_main
    from reachy_mini.daemon.backend.mockup_sim.backend import MockupSimBackend
    from reachy_mini.kinematics import AnalyticalKinematics
    from reachy_mini.utils import create_head_pose

    daemon_main.MdnsServiceRegistration.register = lambda self: None  # no LAN advertisement
    st: dict = {"backend": None, "thread": None, "ticks": [], "ik": [], "dumped": None, "tracking": None}

    ukm = MockupSimBackend.update_head_kinematics_model

    def ukm_timed(self, *a, **k):  # called once per control-loop iteration by MockupSimBackend.run
        if st["thread"] is None:
            st["backend"], st["thread"] = self, threading.get_ident()
        if threading.get_ident() == st["thread"]:
            st["ticks"].append(time.monotonic())
        return ukm(self, *a, **k)

    MockupSimBackend.update_head_kinematics_model = ukm_timed

    from reachy_mini.daemon.backend.abstract import Backend

    upd = Backend.update_target_head_joints_from_ik

    def upd_logged(self, pose=None, body_yaw=None):  # the raw target the control loop passes in
        if threading.get_ident() == st["thread"]:
            st["raw_target"] = None if pose is None else np.array(pose, float)
        return upd(self, pose, body_yaw)

    Backend.update_target_head_joints_from_ik = upd_logged

    ik = AnalyticalKinematics.ik

    def ik_logged(self, pose, body_yaw=0.0, *a, **k):
        j = ik(self, pose, body_yaw, *a, **k)
        b = st["backend"]
        if b is not None and threading.get_ident() == st["thread"]:
            tgt = st.get("raw_target")
            tgt = np.eye(4) if tgt is None else tgt
            st["ik"].append((time.monotonic(), np.array(tgt, float), np.array(pose, float), float(body_yaw),
                             np.array(j, float)))
        return j

    AnalyticalKinematics.ik = ik_logged

    def control() -> None:
        while True:
            time.sleep(0.05)
            try:
                c = json.loads(ctrl.read_text())
            except (OSError, ValueError):
                continue
            b = st["backend"]
            if b is None:
                continue
            trk = c.get("tracking")
            if trk != st["tracking"]:
                st["tracking"] = trk
                if trk:
                    b._tracking_aim = create_head_pose(pitch=trk[0], yaw=trk[1], degrees=True)
                    b._tracking_weight = trk[2]
                else:
                    b._tracking_aim, b._tracking_weight = None, 0.0
                b.ik_required = True
            if c.get("dump") and c["dump"] != st["dumped"]:
                st["dumped"] = c["dump"]
                _dump(Path(c["dump"]), st)

    threading.Thread(target=control, daemon=True).start()
    sys.argv = ["reachy-mini-daemon", *daemon_argv]
    daemon_main.main()


def _dump(path: Path, st: dict) -> None:
    b = st["backend"]
    ik = list(st["ik"])
    out = dict(ticks=np.array(st["ticks"]),
               ik_t=np.array([r[0] for r in ik]), ik_target=np.array([r[1] for r in ik]),
               ik_pose=np.array([r[2] for r in ik]), ik_body_yaw=np.array([r[3] for r in ik]),
               ik_joints=np.array([r[4] for r in ik]))
    f = getattr(b, "pose_filter", None)
    if f is not None and hasattr(f, "ticks"):
        h = list(f.ticks)
        out.update(h_t=np.array([k.t for k in h]), h_cost=np.array([k.cost_s for k in h]),
                   h_cls=np.array([k.cls for k in h]), h_req=np.array([k.request_clearance_mm for k in h]),
                   h_out=np.array([k.clearance_mm for k in h]), h_mod=np.array([k.modified for k in h]),
                   h_by_in=np.array([k.body_yaw_in for k in h]), h_by_out=np.array([k.body_yaw_out for k in h]),
                   h_pose_in=np.array([k.pose_in for k in h]), h_pose_out=np.array([k.pose_out for k in h]),
                   h_fcost=np.array([getattr(k, "filter_cost_s", np.nan) for k in h]),
                   h_late=np.array([getattr(k, "late", False) for k in h]))
    tmp = path.with_suffix(".tmp.npz")
    np.savez_compressed(tmp, **out)
    tmp.rename(path)


# --------------------------------------------------------------------------- client side (scenario)

def _head(t: float):
    """Risky stream: lateral roll sweep with the head lowered (period 4 s)."""
    from reachy_mini.utils import create_head_pose

    return create_head_pose(z=-12, roll=28 * np.sin(2 * np.pi * t / 4), pitch=8, mm=True, degrees=True)


def _wobble(t: float):
    """Speech-like offsets (x, y, z [m], roll, pitch, yaw [rad]), about 3 Hz."""
    s = np.sin(2 * np.pi * 3.1 * t)
    return [0.0, 0.0, -0.004 - 0.003 * s, np.radians(3.0) * s, np.radians(4.0) * np.sin(2 * np.pi * 2.3 * t), 0.0]


def scenario(ctrl: Path, out: Path, mode: str) -> dict:
    import requests
    from websockets.sync.client import connect

    base = f"http://127.0.0.1:{PORT}"
    marks: dict[str, float] = {}

    def mark(name):
        marks[name] = time.monotonic()

    def write_ctrl(**c):
        tmp = ctrl.with_suffix(".tmp")
        tmp.write_text(json.dumps(c))
        tmp.rename(ctrl)

    ws = connect(f"ws://127.0.0.1:{PORT}/ws/sdk", ping_interval=None)

    def send(msg):
        ws.send(json.dumps(msg))

    def stream(duration, offsets):
        t0 = time.monotonic()
        k = 0
        while (t := time.monotonic() - t0) < duration:
            send({"type": "set_target", "head": _head(t).ravel().tolist()})
            if offsets:
                send({"type": "set_speech_offsets", "offsets": _wobble(t)})
            k += 1
            time.sleep(max(0.0, t0 + k * 0.02 - time.monotonic()))

    mark("settle")
    send({"type": "set_target", "head": _head(0.0).ravel().tolist()})
    time.sleep(2.0)
    mark("stream")
    stream(8.0, False)
    mark("stream+offsets")
    write_ctrl(tracking=list(TRACKING_AIM))
    time.sleep(0.1)
    stream(8.0, True)
    write_ctrl(tracking=None)
    send({"type": "set_speech_offsets", "offsets": [0.0] * 6})
    time.sleep(0.3)
    mark("dying1+wobble")
    send({"type": "set_speech_offsets", "offsets": [0.0, 0.0, -0.004, np.radians(3.0), 0.0, 0.0]})
    r = requests.post(f"{base}/api/move/play/recorded-move-dataset/{DATASET}/dying1", timeout=30)
    r.raise_for_status()
    time.sleep(0.5)
    while requests.get(f"{base}/api/move/running", timeout=5).json():
        time.sleep(0.1)
    send({"type": "set_speech_offsets", "offsets": [0.0] * 6})
    mark("idle")
    send({"type": "set_target", "head": np.eye(4).ravel().tolist()})
    time.sleep(8.0)
    mark("end")
    ws.close()
    dump = out / f"{mode}.npz"
    write_ctrl(dump=str(dump))
    for _ in range(100):
        if dump.exists():
            break
        time.sleep(0.1)
    return marks


FACTORY = {"v1": "reachy_collision.daemon_hook:make_filter", "v2-causal": "reachy_collision.daemon_hook:make_filter_v2_causal"}


def run(out: Path, modes: list[str], kind: str = "v1", pythonpath: str = "", pipeline: bool = False) -> None:
    import requests

    out = out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    home = tempfile.mkdtemp(prefix="e1-home-")
    env = dict(os.environ, HOME=home, DO_NOT_TRACK="1", HF_HUB_OFFLINE="1",
               HF_HOME=os.environ.get("HF_HOME", os.path.expanduser("~/.cache/huggingface")),
               PYTHONPATH=os.pathsep.join([p for p in (str(ROOT), pythonpath, os.environ.get("PYTHONPATH", "")) if p]),
               SAFESHELL_PIPELINE="1" if pipeline else "0")
    all_marks = {}
    for mode in modes:
        ctrl = out / f"{mode}.ctrl.json"
        ctrl.write_text("{}")
        argv = ["--mockup-sim", "--no-media", "--headless", "--no-nfc", "--no-preload-datasets",
                "--dataset-update-interval", "0", "--fastapi-host", "127.0.0.1", "--fastapi-port", str(PORT),
                "--robot-name", "e1-sim", "--log-level", "INFO"]
        if mode != "off":
            argv += ["--pose-filter", FACTORY[kind], "--pose-filter-mode", mode]
        log = open(out / f"{mode}.daemon.log", "w")
        p = subprocess.Popen([sys.executable, __file__, "launch", "--ctrl", str(ctrl), "--", *argv],
                             env=env, stdout=log, stderr=subprocess.STDOUT, cwd=home)
        try:
            for _ in range(600):
                try:
                    if requests.get(f"http://127.0.0.1:{PORT}/api/daemon/status", timeout=1).json()["state"] == "running":
                        break
                except (requests.RequestException, ValueError, KeyError):
                    pass
                if p.poll() is not None:
                    raise RuntimeError(f"daemon exited, see {log.name}")
                time.sleep(0.2)
            else:
                raise RuntimeError("daemon did not start")
            time.sleep(4.0)  # wake-up move
            all_marks[mode] = scenario(ctrl, out, mode)
        finally:
            p.terminate()
            try:
                p.wait(20)
            except subprocess.TimeoutExpired:
                p.kill()
            log.close()
            ctrl.unlink(missing_ok=True)
    (out / "marks.json").write_text(json.dumps(all_marks, indent=1))
    (out / "filter.json").write_text(json.dumps({"filter": kind, "pipeline": pipeline}))
    report(out)


# --------------------------------------------------------------------------- analysis

def _between(t, a, b):
    return (t >= a) & (t < b)


def report(out: Path) -> str:
    sys.path.insert(0, str(ROOT))
    from reachy_collision.daemon_hook import DaemonPoseFilter
    from reachy_collision.frames import xyzrpy_from_pose

    marks = json.loads((out / "marks.json").read_text())
    fj = json.loads((out / "filter.json").read_text()) if (out / "filter.json").exists() else {}
    kind, pipelined = fj.get("filter", "v1"), fj.get("pipeline", False)
    pred = None
    if kind == "v1":
        clear = DaemonPoseFilter(mode="log", summary_s=0).native  # clearance queries only
        title = "safeshell v1 native, pollen-coarse, margin 5 mm, max_queries 256"
    else:
        from reachy_collision.daemon_hook import _glue
        from reachy_collision.frames import world_to_body

        v2 = _glue().build_v2()

        class _Clear:  # rim60 + exact head hull, as filter v2
            def clearance(self, pose, body_yaw):
                return v2.contact_body(world_to_body(np.asarray(pose, float), float(body_yaw)))[0]

        def pred(poses, yaws):  # min predicted head slack / rod criterion of a 50 Hz command sequence
            from reachy_collision.filter_v2 import (ROD_CONTACT_CAP_MM, ROD_CONTACT_TAU_S, ROD_CONTACT_VCAP_MM_S)

            p = v2.predict_move(np.array([world_to_body(np.asarray(q, float), float(y)) for q, y in zip(poses, yaws)]))
            need = np.minimum(ROD_CONTACT_TAU_S * np.maximum(p["rod_v"] - ROD_CONTACT_VCAP_MM_S, 0), ROD_CONTACT_CAP_MM)
            return float(np.nanmin(p["head_slack"])), float(np.nanmin(np.min(p["rod_c"] - need, axis=1)))

        clear = _Clear()
        title = ("safeshell v2 causal native (rim60 + exact head hull, rods, lag-model prediction, max_queries "
                 f"{os.environ.get('SAFESHELL_MAX_QUERIES', '600')}); predicted: min head slack (>= 0: 3 mm above the "
                 "region's contact level) / rod criterion (< 0: predicted rod hit) of the hook input and of the IK input")
        if pipelined:
            title += ("\nPIPELINED (SAFESHELL_PIPELINE=1): the filter runs on a worker thread one tick behind; hook cost = "
                      "the control loop's call, worker = the filter step on the worker thread")
    from importlib.metadata import version

    lines = [f"E1 daemon pose-filter hook, mockup simulation on the Mac (reachy_mini {version('reachy_mini')} + patch)",
             title, ""]
    summary = {}
    for mode, m in marks.items():
        d = np.load(out / f"{mode}.npz")
        ticks = d["ticks"]
        # the hook runs just before IK in the same control-loop tick: pair each IK call with the last hook call
        pair = np.searchsorted(d["h_t"], d["ik_t"], side="right") - 1 if "h_t" in d.files else None
        lines.append(f"== mode {mode}")
        lines.append(f"{'phase':16s} {'ticks':>5s} {'Hz':>6s} {'dt p50':>7s} {'dt sd':>6s} {'dt p99':>7s} "
                     f"{'dt max':>7s} | {'hook p50':>8s} {'p99':>6s} {'max':>6s} [us] | {'offset mm/deg':>9s} | "
                     f"{'min clr in':>10s} {'IK input':>8s} [mm] | {'modif':>5s}")
        summary[mode] = {}
        names = [k for k in PHASES if k in m] + ["end"]
        for a, b in zip(names[:-1], names[1:]):
            if a == "settle":
                continue
            ta, tb = m[a], m[b]
            tk = ticks[_between(ticks, ta, tb)]
            dt = np.diff(tk) * 1e3
            row = dict(ticks=len(tk), hz=(len(tk) - 1) / (tk[-1] - tk[0]), dt_p50=np.median(dt), dt_sd=dt.std(),
                       dt_p99=np.percentile(dt, 99), dt_max=dt.max())
            sel = _between(d["ik_t"], ta, tb)
            tgt, pin, jj = d["ik_target"][sel], d["ik_pose"][sel], d["ik_joints"][sel]
            ik_clr = np.array([clear.clearance(p, float(j[0])) for p, j in zip(pin, jj)])
            row["ik_min_clr"] = float(ik_clr.min())
            if pred is not None and len(pin) > 2:
                row["pred_ik_head"], row["pred_ik_rod"] = pred(pin, [float(j[0]) for j in jj])
                if pair is not None:  # hook input, at the body yaw IK resolved on the same tick
                    hp = pair[sel]
                    hin = d["h_pose_in"][hp[hp >= 0]]
                    row["pred_in_head"], row["pred_in_rod"] = pred(hin, [float(j[0]) for j in jj[hp >= 0]])
            hook = "h_t" in d.files
            if hook:
                hs = np.zeros(len(d["h_t"]), bool)  # the hook calls of this phase's IK ticks (paired by time)
                hs[pair[sel][pair[sel] >= 0]] = True
                cost = d["h_cost"][hs] * 1e6
                row.update(hook_p50=np.median(cost), hook_p99=np.percentile(cost, 99), hook_max=cost.max(),
                           req_min_clr=float(d["h_req"][hs].min()), out_min_clr=float(d["h_out"][hs].min()),
                           modified=int(d["h_mod"][hs].sum()), hook_calls=int(hs.sum()))
                # offsets seen by the hook: hook input vs the raw set_target pose (same tick, paired by time)
                hp = pair[sel]
                okp = hp >= 0
                pin_h, tgt_h = d["h_pose_in"][hp[okp]], tgt[okp]
                off = [np.linalg.norm(xyzrpy_from_pose(p)[:3] - xyzrpy_from_pose(t)[:3]) * 1e3
                       for p, t in zip(pin_h, tgt_h)]
                row["offset_mm_max"] = float(np.max(off)) if off else 0.0
                ang = [np.degrees(np.arccos(np.clip((np.trace(p[:3, :3] @ t[:3, :3].T) - 1) / 2, -1, 1)))
                       for p, t in zip(pin_h, tgt_h)]
                row["offset_deg_max"] = float(np.max(ang)) if ang else 0.0
                # what IK received: the hook's output (enforce) or its input (log)
                ref = (d["h_pose_out"] if mode == "enforce" else d["h_pose_in"])[hp[okp]]
                row["ik_vs_hook_mm"] = float(np.max(np.abs(ref[:, :3, 3] - pin[okp][:, :3, 3])) * 1e3) if okp.any() else 0.0
            else:
                row["req_min_clr"] = float(np.min(
                    [clear.clearance(p, float(j[0])) for p, j in zip(pin, jj)])) if len(pin) else np.nan
            summary[mode][a] = {k: float(v) for k, v in row.items()}
            lines.append(
                f"{a:16s} {row['ticks']:5d} {row['hz']:6.2f} {row['dt_p50']:7.2f} {row['dt_sd']:6.2f} "
                f"{row['dt_p99']:7.2f} {row['dt_max']:7.2f} | "
                + (f"{row['hook_p50']:8.0f} {row['hook_p99']:6.0f} {row['hook_max']:6.0f}      | "
                   f"{row['offset_mm_max']:4.1f}/{row['offset_deg_max']:4.1f} | " if hook else f"{'-':>8s} {'-':>6s} {'-':>6s}      | {'-':>9s} | ")
                + f"{row['req_min_clr']:10.1f} {row['ik_min_clr']:8.1f}      | "
                + (f"{row['modified']:5d}" if hook else f"{'-':>5s}")
                + (f" | pred in {row.get('pred_in_head', np.nan):+6.1f}/{row.get('pred_in_rod', np.nan):+5.1f} IK "
                   f"{row['pred_ik_head']:+6.1f}/{row['pred_ik_rod']:+5.1f}" if "pred_ik_head" in row else ""))
        if "h_fcost" in d.files and np.isfinite(d["h_fcost"]).any():
            fc = d["h_fcost"][np.isfinite(d["h_fcost"])] * 1e6
            lines.append(f"worker (filter step) cost p50 {np.median(fc):.0f} / p99 {np.percentile(fc, 99):.0f} / max "
                         f"{fc.max():.0f} us; late ticks (last output held): {int(d['h_late'].sum())}")
        if "h_t" in d.files:
            lines.append(f"hook calls {len(d['h_t'])}, IK calls {len(d['ik_t'])}; "
                         f"IK input vs {'hook output' if mode == 'enforce' else 'hook input'}: max "
                         f"{max(r.get('ik_vs_hook_mm', 0) for r in summary[mode].values()):.3f} mm")
        lines.append("")
    lines += ["Columns: control-loop iterations in the phase, rate, iteration interval [ms] (median, sd, p99, max);",
              "hook cost per call (Python call included); offset = max translation between the hook input and the raw",
              "set_target pose (tracking + wobble); min clearance of the hook input (in) and of what IK received;",
              "modified = ticks the filter changed. Without the hook, 'in' is the IK input."]
    text = "\n".join(lines)
    (out / "report.txt").write_text(text + "\n")
    (out / "summary.json").write_text(json.dumps(summary, indent=1))
    print(text)
    return text


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("launch")
    a.add_argument("--ctrl", type=Path, required=True)
    a.add_argument("daemon_argv", nargs=argparse.REMAINDER)
    r = sub.add_parser("run")
    r.add_argument("--out", type=Path, default=ROOT / "experiments/09_daemon_hook/results/e1_daemon_sim")
    r.add_argument("--modes", nargs="+", default=["off", "log", "enforce"])
    r.add_argument("--filter", choices=sorted(FACTORY), default="v1")
    r.add_argument("--pythonpath", default="", help="prepended to the daemon's PYTHONPATH (e.g. a local native build)")
    r.add_argument("--pipeline", action="store_true", help="v2-causal pipelined (SAFESHELL_PIPELINE=1)")
    p = sub.add_parser("report")
    p.add_argument("out", type=Path)
    args = ap.parse_args()
    if args.cmd == "launch":
        launch(args.ctrl, [x for x in args.daemon_argv if x != "--"])
    elif args.cmd == "run":
        run(args.out, args.modes, args.filter, args.pythonpath, args.pipeline)
    else:
        report(args.out)


if __name__ == "__main__":
    main()
