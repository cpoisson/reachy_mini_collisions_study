"""Phase-1 (static/slow) verification on the real robot. DRY-RUN BY DEFAULT.

Two modes:

boundary  Slow min-jerk gotos that sweep ONE parameter at a time (z, roll, pitch,
          relative yaw, optionally x/y) from a base pose toward the envelope boundary
          predicted by a table, stopping --stop-mm before the model contact, in
          progressive steps (e.g. 50/75/90/100 % of the way), each segment >= 2 s,
          returning to the base pose in between.
            python -m robot.verify_slow boundary --table experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz
            python -m robot.verify_slow boundary --bases "neutral;z=-20;pitch=15;yaw=30" --params z,roll,pitch,yaw

replay_suspects  Replays the user-reported contact moves (and related ones) time-
          stretched (default speeds 0.25, 0.5, 1.0), each preceded by a 3 s goto to
          the first frame; every frame is annotated with the model clearance.
            python -m robot.verify_slow replay_suspects --moves dance:headbanger_combo,emo:helpful1 --speeds 0.25,0.5

Nothing moves without --execute. With --execute the script:
  * refuses if an app is running, a move is running, or motors are not "enabled",
  * asks for confirmation (skip with --yes),
  * logs present vs target state at ~20 Hz to --log (JSONL): a growing gap between
    target and present pose at the boundary is the contact signature,
  * on Ctrl-C stops streaming and sends a 3 s goto back to neutral.
Phase 1 only: no velocity / dynamic envelope work here.
"""

import argparse
import json
import sys
import threading
import time
import urllib.request
from pathlib import Path  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "experiments/shared", ROOT / "experiments/01_envelopes"):  # common, motions, envelope
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np

import motions
from common import GroundTruth, RustIK, pose_from_q, q_from_pose, to_body_frame
from envelope import TableEnvelope

PIDX = {"x": 0, "y": 1, "z": 2, "roll": 3, "pitch": 4, "yaw": 5}
UNIT = {"x": 1e-3, "y": 1e-3, "z": 1e-3, "roll": np.pi / 180, "pitch": np.pi / 180, "yaw": np.pi / 180}


# --------------------------------------------------------------------- robot io
class Robot:
    def __init__(self, host, execute, log):
        self.host, self.execute = host, execute
        self.log = open(log, "a") if execute else None
        self._stop = threading.Event()

    def http(self, method, path, body=None, timeout=3.0):
        req = urllib.request.Request(f"http://{self.host}:8000{path}", method=method,
                                     data=None if body is None else json.dumps(body).encode(),
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read() or b"null")

    def preflight(self):
        app = self.http("GET", "/api/apps/current-app-status")
        if app and app.get("state") in ("starting", "running", "stopping"):
            sys.exit(f"REFUSED: app {app.get('info', {}).get('name')} is {app.get('state')}. Stop it first.")
        if self.http("GET", "/api/move/running"):
            sys.exit("REFUSED: a move is running.")
        mode = self.http("GET", "/api/motors/status")["mode"]
        if mode != "enabled":
            sys.exit(f"REFUSED: motors are '{mode}', expected 'enabled'.")
        print("preflight ok; kinematics:", self.http("GET", "/api/kinematics/info"))

    def start_logger(self, label):
        def run():
            q = "/api/state/full?with_head_joints=true&with_target_head_pose=true&with_target_body_yaw=true&use_pose_matrix=true"
            while not self._stop.is_set():
                try:
                    s = self.http("GET", q, timeout=1.0)
                    s["label"], s["t_local"] = self._label, time.time()
                    self.log.write(json.dumps(s) + "\n")
                except Exception:  # noqa: BLE001
                    pass
                time.sleep(0.05)

        self._label = label
        threading.Thread(target=run, daemon=True).start()

    def goto(self, T, body_yaw, duration):
        body = dict(head_pose={"m": [float(v) for v in np.asarray(T).ravel()]}, body_yaw=float(body_yaw),
                    duration=float(duration), interpolation="minjerk")
        self.http("POST", "/api/move/goto", body)
        time.sleep(duration + 0.3)
        while self.http("GET", "/api/move/running"):
            time.sleep(0.05)

    def set_target(self, T, body_yaw):
        self.http("POST", "/api/move/set_target", dict(target_head_pose={"m": [float(v) for v in np.asarray(T).ravel()]},
                                                       target_body_yaw=float(body_yaw)), timeout=0.5)


def confirm(a, n_seg, total_s):
    print(f"\nPLAN: {n_seg} segments, ~{total_s:.0f} s of motion on {a.host}.")
    if not a.execute:
        print("DRY RUN (add --execute to move the robot).")
        return False
    if not a.yes and input("Type 'move' to execute: ").strip() != "move":
        sys.exit("aborted")
    return True


# --------------------------------------------------------------------- boundary
def parse_base(s):
    q = np.zeros(6)
    if s.strip() in ("", "neutral"):
        return q
    for kv in s.split(","):
        k, v = kv.split("=")
        q[PIDX[k]] = float(v) * UNIT[k]
    return q


def limit_along(tab, ik, q0, p, sign, target_mm, max_val):
    """Largest |value| of parameter p (from base q0, direction sign) with table clearance >= target_mm
    and reachable by IK. Returns the parameter value (SI units)."""
    def ok(v):
        q = q0.copy()
        q[PIDX[p]] = v
        return tab.clearance(pose_from_q(q), 0.0) >= target_mm and ik.reachable(pose_from_q(q))

    lo, hi = q0[PIDX[p]], sign * max_val
    if not ok(lo):
        return None
    if ok(hi):
        return hi
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return lo


def boundary(a):
    tab = TableEnvelope(a.table, 0.0, 0.0, "linear")
    ik, gt = RustIK(), GroundTruth()
    fr = [float(f) for f in a.fractions.split(",")]
    maxv = dict(x=0.03, y=0.04, z=0.04, roll=np.deg2rad(40), pitch=np.deg2rad(40), yaw=np.deg2rad(90))
    plan = []
    for bs in a.bases.split(";"):
        q0 = parse_base(bs)
        if tab.clearance(pose_from_q(q0)) < a.stop_mm + 2:
            print(f"skip base '{bs}': too close to the envelope")
            continue
        for p in a.params.split(","):
            for sign in (+1, -1):
                v = limit_along(tab, ik, q0, p, sign, a.stop_mm, maxv[p])
                if v is None:
                    continue
                for f in fr:
                    q = q0.copy()
                    q[PIDX[p]] = q0[PIDX[p]] + f * (v - q0[PIDX[p]])
                    plan.append((bs, p, sign, f, q0.copy(), q))
    total = sum(2 * a.seg_s + a.hold_s for _ in plan)
    print(f"{'base':10s} {'param':5s} {'frac':>4s} {'target':>9s} | {'table mm':>8s} {'GT simple':>9s} {'GT mesh':>8s}")
    for bs, p, sign, f, q0, q in plan:
        _, ds, dm = gt(q)
        val = q[PIDX[p]] / UNIT[p]
        print(f"{bs:10s} {p:5s} {f:4.2f} {val:+8.1f}{'mm' if p in 'xyz' else '°'} | {tab.clearance(pose_from_q(q)):8.1f} "
              f"{ds*1e3:9.1f} {dm*1e3:8.1f}")
    if not confirm(a, 2 * len(plan), total):
        return
    r = Robot(a.host, True, a.log)
    r.preflight()
    r.start_logger("boundary")
    try:
        for bs, p, sign, f, q0, q in plan:
            r._label = f"{bs}|{p}|{sign}|{f}"
            print("->", r._label)
            r.goto(pose_from_q(q0), 0.0, a.seg_s)
            r.goto(pose_from_q(q), 0.0, a.seg_s)
            time.sleep(a.hold_s)
        r.goto(np.eye(4), 0.0, a.seg_s)
    except KeyboardInterrupt:
        print("interrupted -> neutral")
        r.goto(np.eye(4), 0.0, 3.0)
    r._stop.set()


# -------------------------------------------------------------- replay suspects
def replay(a):
    gt = GroundTruth()
    speeds = [float(s) for s in a.speeds.split(",")]
    moves = a.moves.split(",") if a.moves else list(dict.fromkeys(motions.SUSPECTS + motions.LABELLED))
    seqs = []
    for n in moves:
        t, T, by = motions.load(n)
        d = np.array([gt(q_from_pose(to_body_frame(M, b)))[1:] for M, b in zip(T, by)]) * 1e3
        k = int(np.argmin(d[:, 1]))
        print(f"{n:24s} {t[-1]:4.1f} s  min mesh {d[k,1]:6.1f} mm (simple {d[:,0].min():6.1f}) at t={t[k]:.2f} s  "
              f"frames < 3 mm: {np.mean(d[:,1] < 3):.0%}")
        seqs.append((n, t, T, by, d))
    plan = [(n, s) for s in speeds for (n, *_rest) in seqs]  # all moves slow first, then faster
    total = sum(seqs[[x[0] for x in seqs].index(n)][1][-1] / s + 6 for n, s in plan)
    for n, s in plan:
        print(f"  replay {n} at {s:.2f}x")
    if not confirm(a, len(plan), total):
        return
    r = Robot(a.host, True, a.log)
    r.preflight()
    r.start_logger("replay")
    try:
        for n, s in plan:
            _, t, T, by, d = seqs[[x[0] for x in seqs].index(n)]
            if a.skip_below is not None and d[:, 1].min() < a.skip_below:
                print(f"skip {n}: model min {d[:,1].min():.1f} < --skip-below")
                continue
            r._label = f"{n}|{s}"
            print("->", r._label)
            r.goto(T[0], by[0], 3.0)
            t0 = time.monotonic()
            for i in range(len(t)):
                ti = t0 + t[i] / s
                time.sleep(max(0.0, ti - time.monotonic()))
                r.set_target(T[i], by[i])
            time.sleep(0.5)
            r.goto(np.eye(4), 0.0, 3.0)
            if s < 1.0 and not a.yes and input("next? [Enter / q] ").strip() == "q":
                break
    except KeyboardInterrupt:
        print("interrupted -> neutral")
        r.goto(np.eye(4), 0.0, 3.0)
    r._stop.set()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="mode", required=True)
    for name in ("boundary", "replay_suspects"):
        p = sub.add_parser(name)
        p.add_argument("--host", default="reachy-mini.local")
        p.add_argument("--execute", action="store_true", help="actually move the robot")
        p.add_argument("--yes", action="store_true", help="skip interactive confirmations")
        p.add_argument("--log", default=f"verify_{name}.jsonl")
    b = sub.choices["boundary"]
    b.add_argument("--table", default="experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz")
    b.add_argument("--bases", default="neutral;z=-20;pitch=15;yaw=30;yaw=-30")
    b.add_argument("--params", default="z,roll,pitch,yaw")
    b.add_argument("--stop-mm", type=float, default=5.0, help="stop this far (model clearance) before contact")
    b.add_argument("--fractions", default="0.5,0.75,0.9,1.0")
    b.add_argument("--seg-s", type=float, default=2.5, help="duration of each goto (>= 2 s)")
    b.add_argument("--hold-s", type=float, default=1.0)
    rp = sub.choices["replay_suspects"]
    rp.add_argument("--moves", default=None, help="comma list, default = motions.SUSPECTS + motions.LABELLED")
    rp.add_argument("--speeds", default="0.25,0.5,1.0")
    rp.add_argument("--skip-below", type=float, default=None, help="skip moves whose model min clearance is below this (mm)")
    a = ap.parse_args()
    if getattr(a, "seg_s", 2.0) < 2.0:
        sys.exit("--seg-s must be >= 2 s (Phase 1 = slow)")
    boundary(a) if a.mode == "boundary" else replay(a)
