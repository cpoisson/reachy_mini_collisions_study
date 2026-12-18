"""Hand-guided contact recording + calibration of the collision model (Phase 1, static).

record:  python -m robot.record_limits record --host reachy-mini.local --out contacts.jsonl
    1. checks that no app and no move is running,
    2. asks the daemon for gravity_compensation (POST /api/motors/set_mode/gravity_compensation).
       NOTE: in reachy_mini 1.15.1 this mode needs the daemon to run with
       --kinematics-engine Placo; with the default AnalyticalKinematics the daemon
       answers 409. The script then stops, unless --allow-disabled is given, in which
       case it uses mode "disabled" (no torque: SUPPORT THE HEAD, it will sink).
    3. polls GET /api/state/full?with_head_joints=true&use_pose_matrix=true at ~20 Hz
       and appends every sample to the JSONL file. Keys (terminal, no Enter needed):
         c / space : tag the latest sample as "contact"  (head touching the shell)
         n         : tag as "near" (clearly about 1-2 mm before contact)
         q         : quit
    The motor mode is NOT changed back automatically (re-enabling torque makes the
    head go to its current target). Use --restore-mode enabled only if you know the
    target equals the present pose; otherwise restore from the dashboard.
    No motion command is ever sent by this script.

compare: python -m robot.record_limits compare contacts.jsonl [--table experiments/01_envelopes/results/table_mesh_...npz]
    For every tagged sample: pose relative to the rotating body, analytic FK check
    from head_joints, simple + mesh model clearance, table prediction. The mesh
    clearance at real contacts is the model error: if > 0 the model is optimistic
    there and the margin must exceed it; if < 0 the model is conservative.
"""

import argparse
import json
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
for _p in (ROOT, ROOT / "experiments/shared", ROOT / "experiments/01_envelopes"):  # common, motions, envelope
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def http(host, method, path, body=None, timeout=2.0):
    req = urllib.request.Request(f"http://{host}:8000{path}", method=method,
                                 data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read() or b"null")


def preflight(host):
    app = http(host, "GET", "/api/apps/current-app-status")
    if app and app.get("state") in ("starting", "running", "stopping"):
        sys.exit(f"An app holds the robot ({app.get('info', {}).get('name')}, {app.get('state')}). Stop it first.")
    moves = http(host, "GET", "/api/move/running")
    if moves:
        sys.exit(f"A move is running ({moves}). Wait or stop it first.")
    return http(host, "GET", "/api/kinematics/info")


class Keys:
    def __enter__(self):
        import termios
        import tty

        self.fd = sys.stdin.fileno()
        self.old = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self

    def __exit__(self, *a):
        import termios

        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)

    def get(self):
        import select

        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None


def record(a):
    info = preflight(a.host)
    print("kinematics:", info)
    mode = "gravity_compensation"
    try:
        print(http(a.host, "POST", f"/api/motors/set_mode/{mode}"))
    except urllib.error.HTTPError as e:
        msg = e.read().decode(errors="replace")
        if not a.allow_disabled:
            sys.exit(f"gravity_compensation refused ({e.code}: {msg}).\n"
                     "Restart the daemon with --kinematics-engine Placo, or rerun with --allow-disabled "
                     "(torque off: hold the head!).")
        mode = "disabled"
        input("Torque will be switched OFF. Hold the head, then press Enter...")
        print(http(a.host, "POST", f"/api/motors/set_mode/{mode}"))
    q = "/api/state/full?with_head_joints=true&use_pose_matrix=true&with_body_yaw=true&with_control_mode=true"
    period = 1.0 / a.rate
    n = nc = 0
    last = None
    print("recording: c/space=contact  n=near  q=quit")
    with open(a.out, "a") as f, Keys() as k:
        t_next = time.monotonic()
        while True:
            key = k.get()
            if key == "q":
                break
            if key in ("c", " ", "n") and last is not None:
                tag = "contact" if key in ("c", " ") else "near"
                f.write(json.dumps(dict(last, tag=tag)) + "\n")
                nc += 1
                print(f"\r[{tag} #{nc}] z={last['head_pose']['m'][11]*1e3:.1f} mm      ")
            try:
                s = http(a.host, "GET", q, timeout=1.0)
                s["t_local"] = time.time()
                s["mode_requested"] = mode
                last = dict(s, tag=None)
                f.write(json.dumps(last) + "\n")
                n += 1
            except Exception as e:  # noqa: BLE001
                print("poll error:", e)
            t_next += period
            time.sleep(max(0.0, t_next - time.monotonic()))
    print(f"\n{n} samples, {nc} tagged -> {a.out}")
    if a.restore_mode:
        print(http(a.host, "POST", f"/api/motors/set_mode/{a.restore_mode}"))
    else:
        print(f"Motor mode left in '{mode}'. Restore it from the dashboard when the head is supported.")


def compare(a):
    import numpy as np

    from common import GroundTruth, q_from_pose, to_body_frame
    from envelope import TableEnvelope
    from reachy_mini.kinematics.analytical_kinematics import AnalyticalKinematics

    gt = GroundTruth()
    ak = AnalyticalKinematics(automatic_body_yaw=False)
    tab = TableEnvelope(a.table, 0.0, 0.0, "linear") if a.table else None
    rows = []
    for line in open(a.file):
        s = json.loads(line)
        if s.get("tag") not in ("contact", "near"):
            continue
        T = np.array(s["head_pose"]["m"]).reshape(4, 4)
        by = float(s["body_yaw"])
        Tfk = ak.fk(np.array(s["head_joints"]), no_iterations=10)
        q = q_from_pose(to_body_frame(T, by))
        reach, ds, dm = gt(q)
        dt = tab.clearance(T, by) if tab else float("nan")
        rows.append((s["tag"], q, ds * 1e3, dm * 1e3, dt, np.abs(Tfk[:3, 3] - T[:3, 3]).max() * 1e3))
        print(f"{s['tag']:7s} x,y,z={q[0]*1e3:5.1f},{q[1]*1e3:5.1f},{q[2]*1e3:5.1f} mm  r,p,relyaw={np.rad2deg(q[3]):5.1f},"
              f"{np.rad2deg(q[4]):5.1f},{np.rad2deg(q[5]):5.1f} deg | simple {ds*1e3:6.1f}  mesh {dm*1e3:6.1f}  "
              f"table {dt:6.1f} mm | FK check {rows[-1][5]:.2f} mm")
    c = np.array([r[3] for r in rows if r[0] == "contact"])
    if len(c):
        print(f"\nmesh clearance at {len(c)} real contacts: min {c.min():.1f}  median {np.median(c):.1f}  max {c.max():.1f} mm")
        print(f"=> model optimism (worst) = {max(c.max(), 0):.1f} mm; suggested margin >= {max(c.max(), 0) + 2:.1f} mm "
              f"(worst optimism + 2 mm repeatability); median conservatism {-np.median(c):.1f} mm")
        cs = np.array([r[2] for r in rows if r[0] == "contact"])
        print(f"simple (Placo) model at contacts: min {cs.min():.1f} median {np.median(cs):.1f} max {cs.max():.1f} mm")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record")
    r.add_argument("--host", default="reachy-mini.local")
    r.add_argument("--out", default="contacts.jsonl")
    r.add_argument("--rate", type=float, default=20.0)
    r.add_argument("--allow-disabled", action="store_true")
    r.add_argument("--restore-mode", choices=["enabled", "disabled", "gravity_compensation"], default=None)
    c = sub.add_parser("compare")
    c.add_argument("file")
    c.add_argument("--table", default=None)
    a = ap.parse_args()
    record(a) if a.cmd == "record" else compare(a)
