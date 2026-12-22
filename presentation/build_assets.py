"""Precompute every asset of the presentation (geometry, runs, filter prototypes, slices).

Run from anywhere, with the study's environment (requirements.txt, reachy_mini 1.15.1):
    python presentation/build_assets.py
It reads the study code and results/ (it never writes into results/) and writes
presentation/assets/{data/*.json, visual/*.stl}.

Everything shown in the slides is either copied from results/ or computed here with the
study's own code (common.Clearance('mesh') = coal GJK/EPA on the coarse convex meshes).
"""

from __future__ import annotations

import json
import os
import shutil
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
os.environ.setdefault("HF_HUB_OFFLINE", "1")  # the emotions dataset revision pinned in motions.py is read from the local cache
ROOT = os.path.dirname(HERE)
sys.path[:0] = [ROOT, os.path.join(ROOT, "experiments", "shared"), os.path.join(ROOT, "experiments", "01_envelopes")]
os.chdir(ROOT)

import coal  # noqa: E402
import numpy as np  # noqa: E402
from scipy.spatial import ConvexHull  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

from common import (BOUNDS, HEAD_Z_OFFSET, URDF_DIR, Clearance, frame_constants,  # noqa: E402
                    pose_from_q, q_from_pose, to_body_frame)
from envelope import HullFilter, TableEnvelope  # noqa: E402

OUT = os.path.join(HERE, "assets", "data")
VIS = os.path.join(HERE, "assets", "visual")
os.makedirs(OUT, exist_ok=True)
os.makedirs(VIS, exist_ok=True)
MARGIN = 5.0
S = np.array([1e3, 1e3, 1e3, 180 / np.pi, 180 / np.pi, 180 / np.pi])  # SI -> mm / deg
LABEL = {"dying1": "HEAVY hit", "dance2": "hit", "dance3": "hit", "side_peekaboo": "slight hit", "fear1": "hit",
         "lonely1": "hit", "curious1": "no hit", "amazed1": "no hit", "downcast1": "no hit", "welcoming2": "no hit",
         "relief1": "no hit", "waiting": "no hit", "proud3": "no hit"}
ORDER = list(LABEL)
SHELL_NAMES = ["front_0", "front_1", "front_2", "back_0", "back_1", "back_2", "back_3"]

mesh = Clearance("mesh")
REQ, RES = coal.DistanceRequest(), coal.DistanceResult()


def r2(a, nd=2):
    return np.round(np.asarray(a, dtype=float), nd).tolist()


def dump(name, obj):
    p = os.path.join(OUT, name)
    with open(p, "w") as f:
        json.dump(obj, f, separators=(",", ":"))
    print(f"  wrote {os.path.relpath(p, ROOT)} ({os.path.getsize(p)/1024:.0f} KB)")


def clear_q(qmmdeg):
    """mesh clearance [mm] of a relative pose given in mm/deg."""
    return mesh(pose_from_q(np.asarray(qmmdeg, dtype=float) / S)) * 1e3


def clear_detail(T_rel):
    """min clearance [mm] + witness points (body_down frame, mm) + shell piece index."""
    X = mesh.head_in_body(T_rel)
    gh, Th = mesh.head[0]
    Xh = X @ Th
    th = coal.Transform3s(Xh[:3, :3], Xh[:3, 3])
    best = None
    for i, (gs, Ts) in enumerate(mesh.shell):
        RES.clear()
        d = coal.distance(gh, th, gs, coal.Transform3s(Ts[:3, :3], Ts[:3, 3]), REQ, RES)
        if best is None or d < best[0]:
            best = (d, np.array(RES.getNearestPoint1()), np.array(RES.getNearestPoint2()), i)
    d, p1, p2, i = best
    return d * 1e3, p1 * 1e3, p2 * 1e3, i


def hull_export(P):
    """convex hull of points P (mm): vertices, outward triangles, unique face normals, unique edges."""
    h = ConvexHull(P)
    V = P[h.vertices]
    remap = {int(v): k for k, v in enumerate(h.vertices)}
    tris, normals = [], []
    for s, eq in zip(h.simplices, h.equations):
        a, b, c = (remap[int(x)] for x in s)
        n = np.cross(V[b] - V[a], V[c] - V[a])
        if n @ eq[:3] < 0:
            b, c = c, b
        tris.append([a, b, c])
        normals.append(eq[:3])
    # unique face normals (coplanar triangles merged)
    un = []
    for n in normals:
        if not any(np.dot(n, m) > 1 - 1e-9 for m in un):
            un.append(n)
    # unique edges, excluding diagonals inside coplanar facets
    edges = {}
    for t, eq in zip(tris, h.equations):
        for e in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0])):
            k = tuple(sorted(e))
            edges.setdefault(k, []).append(eq[:3])
    keep = [(k, ns) for k, ns in edges.items() if not (len(ns) == 2 and np.dot(ns[0], ns[1]) > 1 - 1e-9)]
    E = [list(k) for k, _ in keep]
    EN = [r2(np.array(ns[:2]), 6) for _, ns in keep]  # the two adjacent outward face normals (Gauss-map arc)
    return dict(v=r2(V, 4), f=tris, n=r2(np.array(un), 6), e=E, en=EN)


def minkowski_sphere(P, r_mm, n=48):
    """vertices of hull(P) (+) sphere(r): points of P offset along a geodesic sphere sampling (outer approx)."""
    # Fibonacci sphere; a polytope circumscribing the sphere would be slightly larger, this is for display only
    k = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * k / n)
    th = np.pi * (1 + 5 ** 0.5) * k
    D = np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]
    Q = (P[:, None, :] + r_mm * D[None]).reshape(-1, 3)
    return hull_export(Q)


# ------------------------------------------------------------------ geometry
def build_geometry():
    print("geometry")
    gh, Th = mesh.head[0]
    H = (np.array(gh.points()) @ Th[:3, :3].T + Th[:3, 3]) * 1e3  # xl_330 frame, mm
    shell = []
    tops = []
    for name, (gs, Ts) in zip(SHELL_NAMES, mesh.shell):
        P = (np.array(gs.points()) @ Ts[:3, :3].T + Ts[:3, 3]) * 1e3  # body_down frame, mm
        e = hull_export(P)
        e["name"] = name
        e["inflated5"] = minkowski_sphere(np.array(e["v"]), MARGIN)
        e["inflated5"] = dict(v=r2(e["inflated5"]["v"], 1), f=e["inflated5"]["f"])
        shell.append(e)
        tops.append(float(P[:, 2].max()))
    T_bd0_inv = mesh.T_bd0_inv.copy()
    T_bd0_inv[:3, 3] *= 1e3
    T_head_xl = mesh.T_head_xl.copy()
    T_head_xl[:3, 3] *= 1e3

    # Placo primitives (robot_simple_collision.urdf)
    c = frame_constants()
    prims = []
    for g, T in c["shell"]:
        T = T.copy()
        T[:3, 3] *= 1e3
        if isinstance(g, coal.Cylinder):
            prims.append(dict(type="cylinder", r=g.radius * 1e3, hl=g.halfLength * 1e3, T=r2(T, 5), frame="body"))
        else:
            prims.append(dict(type="box", half=r2(np.array(g.halfSide) * 1e3, 3), T=r2(T, 5), frame="body"))
    g, T = c["head"]
    T = T.copy()
    T[:3, 3] *= 1e3
    prims.append(dict(type="cylinder", r=g.radius * 1e3, hl=g.halfLength * 1e3, T=r2(T, 5), frame="head"))

    # capsule + spheres proxy (experiments/01_envelopes/results/proxy_mesh.npz, fit_proxy.py)
    px = np.load("experiments/01_envelopes/results/proxy_mesh.npz")
    proxy = dict(A=r2(px["A"] * 1e3, 3), B=r2(px["B"] * 1e3, 3), rh=float(px["rh"] * 1e3),
                 P=r2(px["P"] * 1e3, 2), n=int(len(px["P"])))

    # plane filter (experiments/01_envelopes/results/plane_head32.npz + calibrated plane height from experiments/01_envelopes/results/plane_eval_m5.json)
    pl = np.load("experiments/01_envelopes/results/plane_head32.npz")
    h_plane = json.load(open("experiments/01_envelopes/results/plane_eval_m5.json"))["plane-32"]["delta"]
    hf = HullFilter("experiments/01_envelopes/results/plane_head32.npz", "plane", h_plane, MARGIN)
    X0 = mesh.head_in_body(np.eye(4))
    zfull = ((np.array(gh.points()) @ Th[:3, :3].T + Th[:3, 3]) @ X0[:3, :3].T + X0[:3, 3])[:, 2].min() * 1e3
    plane = dict(h=h_plane, err=float(pl["err"]) * 1e3, R=r2(pl["R"] * 1e3, 3), hull32=hull_export(pl["R"] * 1e3),
                 neutral_clearance=float(hf.clearance(np.eye(4))),
                 neutral_lowest_full_hull=float(zfull),
                 neutral_lowest_reduced=float(hf.clearance(np.eye(4)) + h_plane + float(pl["err"]) * 1e3))

    # visual meshes (robot.urdf), placements relative to the xl_330 / body_down_3dprint frames
    visuals = []
    visuals_full = []
    try:
        import pinocchio as pin
        import placo

        robot = placo.RobotWrapper(os.path.join(URDF_DIR, "robot.urdf"), 0)
        robot.update_kinematics()
        m = robot.model
        d = m.createData()
        pin.forwardKinematics(m, d, robot.state.q.copy())
        pin.updateFramePlacements(m, d)
        vm = robot.visual_model
        gd = vm.createData()
        pin.updateGeometryPlacements(m, d, vm, gd)
        F = {"head": np.linalg.inv(_se3(d.oMf[m.getFrameId("xl_330")])),
             "body": np.linalg.inv(_se3(d.oMf[m.getFrameId("body_down_3dprint")]))}
        want = {"head_front_3dprint.stl": "head", "head_back_3dprint.stl": "head", "glasses_dolder_3dprint.stl": "head",
                "big_lens_d40.stl": "head", "small_lens_d30.stl": "head",
                "body_top_3dprint.stl": "body", "body_down_3dprint.stl": "body"}
        for i, go in enumerate(vm.geometryObjects):
            fn = os.path.basename(go.meshPath)
            if fn in want:
                fr = want[fn]
                if (fr == "head") != (m.frames[go.parentFrame].name == "xl_330"):
                    continue
                T = F[fr] @ _se3(gd.oMg[i])
                T[:3, 3] *= 1e3
                shutil.copy(go.meshPath, os.path.join(VIS, fn))
                visuals.append(dict(file=f"assets/visual/{fn}", frame=fr, T=r2(T, 5), scale=r2(np.array(go.meshScale) * 1e3, 4)))
        # full robot for the axes slide: base (world), body (body_down chain), head (xl_330) and antennas
        # (placed at antenna angle 0, relative to xl_330). Stewart motor arms and rods are left out: they
        # move with the platform and are not needed to show the head axes.
        T_world_xl = _se3(d.oMf[m.getFrameId("xl_330")])
        for i, go in enumerate(vm.geometryObjects):
            fn = os.path.basename(go.meshPath)
            if not fn.endswith(".stl"):
                continue
            jn = m.names[go.parentJoint]
            fname = m.frames[go.parentFrame].name
            if jn == "root_joint" or fname == "body_foot_3dprint":
                fr, Tf = "world", np.eye(4)
            elif fname == "body_down_3dprint":
                fr, Tf = "body", F["body"]
            elif fname == "xl_330" or jn in ("left_antenna", "right_antenna"):
                fr, Tf = "head", np.linalg.inv(T_world_xl)
            else:
                continue
            T = Tf @ _se3(gd.oMg[i])
            T[:3, 3] *= 1e3
            shutil.copy(go.meshPath, os.path.join(VIS, fn))
            visuals_full.append(dict(file=f"assets/visual/{fn}", frame=fr, T=r2(T, 5), scale=r2(np.array(go.meshScale) * 1e3, 4),
                                     part="antenna" if "antenna" in fn else fn[:-4]))
    except Exception as ex:  # visual meshes are optional
        print("  visual meshes skipped:", ex)

    geo = dict(
        units="mm", head_z_offset=HEAD_Z_OFFSET * 1e3, T_bd0_inv=r2(T_bd0_inv, 9), T_head_xl=r2(T_head_xl, 9),
        head=hull_export(H), shell=shell, shell_tops=r2(tops, 1), prims=prims, proxy=proxy, plane=plane,
        visuals=visuals, visuals_full=visuals_full, source=f"reachy_mini {_ver()} urdf/assets/collision/coarse",
    )
    dump("geometry.json", geo)
    return geo


def _se3(M):
    T = np.eye(4)
    T[:3, :3] = M.rotation
    T[:3, 3] = M.translation
    return T


def _ver():
    import importlib.metadata as md

    return md.version("reachy_mini")


# ---------------------------------------------------------------- runs
def q_of(p):
    return np.array([p["x"], p["y"], p["z"], p["roll"], p["pitch"], p["yaw"]])


def load_runs():
    runs = {}
    for n in ORDER:
        fr = json.load(open(f"data/played_2026-12-16/{n}.json"))
        t = np.array([d["t"] - fr[0]["t"] for d in fr])
        Q = np.array([q_from_pose(to_body_frame(pose_from_q(q_of(d["head_pose"])), d["body_yaw"])) for d in fr]) * S
        # same convention as real_eval.py: target_body_yaw was not recorded; the commanded body yaw is
        # target_head_joints[0] (first IK output). No frame of the 13 runs misses it; fail loudly if one does.
        tby_rad = np.array([d["target_head_joints"][0] if d.get("target_head_joints") else np.nan for d in fr])
        assert np.all(np.isfinite(tby_rad)), f"{n}: frames without target_head_joints"
        QT = np.array([q_from_pose(to_body_frame(pose_from_q(q_of(d["target_head_pose"])), b))
                       for d, b in zip(fr, tby_rad)]) * S
        by = np.array([d["body_yaw"] for d in fr]) * S[5]
        tby = tby_rad * S[5]
        runs[n] = dict(t=t, Q=Q, QT=QT, by=by, tby=tby)
    return runs


def build_runs(runs):
    print("runs")
    out = {}
    presets = {}
    for n, r in runs.items():
        dm = np.array([clear_q(q) for q in r["Q"]])
        dt = np.array([clear_q(q) for q in r["QT"]])
        k = int(np.argmin(dm))
        d, p1, p2, piece = clear_detail(pose_from_q(r["Q"][k] / S))
        out[n] = dict(label=LABEL[n], t=r2(r["t"], 3), Q=r2(r["Q"], 2), QT=r2(r["QT"], 2), dm=r2(dm), dt=r2(dt),
                      worst=k, worst_mm=round(float(dm.min()), 2), target_min_mm=round(float(dt.min()), 2),
                      max_abs_by_meas=round(float(np.abs(r["by"]).max()), 2),
                      max_abs_by_target_joint=round(float(np.nanmax(np.abs(r["tby"]))), 2))
        presets[n] = dict(q=r2(r["Q"][k], 2), d=round(d, 2), label=LABEL[n])
    dump("runs.json", out)
    return out, presets


# --------------------------------------------------------------- validation set for the JS GJK
def build_validation(presets):
    print("validation (coal reference for the JS distance)")
    rng = np.random.default_rng(7)
    qs = rng.uniform(BOUNDS[:, 0], BOUNDS[:, 1], size=(400, 6)) * S
    names = [f"rand{i}" for i in range(len(qs))]
    from reachy_mini.reachy_mini import SLEEP_HEAD_POSE

    extra = [(n, np.array(p["q"])) for n, p in presets.items()]
    extra.append(("sleep", q_from_pose(SLEEP_HEAD_POSE) * S))
    extra.append(("neutral", np.zeros(6)))
    rows = []
    for n, q in list(zip(names, qs)) + extra:
        d, p1, p2, piece = clear_detail(pose_from_q(np.asarray(q) / S))
        rows.append(dict(name=n, q=r2(q, 4), d=round(d, 4), p1=r2(p1, 3), p2=r2(p2, 3), piece=piece))
    dump("validation.json", rows)
    return rows


# --------------------------------------------------------------- per-axis / table slices
def build_slices(runs):
    print("slices (roll x pitch at lonely1's worst x, y, z, yaw)")
    rl = runs["lonely1"]
    dm = np.array([clear_q(q) for q in rl["Q"]])
    qk = rl["Q"][int(np.argmin(dm))]
    R = np.arange(-40, 40.01, 1.0)
    P = np.arange(-40, 40.01, 1.0)
    tab_lin = TableEnvelope("experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz", MARGIN, 0.34, "linear")
    tab_nn = TableEnvelope("experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz", MARGIN, 0.0, "cellmin")
    ex = np.zeros((len(P), len(R)))
    lin = np.zeros_like(ex)
    nn = np.zeros_like(ex)
    for i, p in enumerate(P):
        for j, rr in enumerate(R):
            q = qk.copy()
            q[3], q[4] = rr, p
            ex[i, j] = clear_q(q)
            lin[i, j] = tab_lin.clearance_q(list(q))
            nn[i, j] = tab_nn.clearance_q(list(q))
    # points of interest: per-move max |roll| and max |pitch| frames (measured)
    pts = {}
    for n in ("lonely1", "amazed1", "waiting", "fear1", "downcast1"):
        Q = runs[n]["Q"]
        kr, kp = int(np.argmax(np.abs(Q[:, 3]))), int(np.argmax(np.abs(Q[:, 4])))
        pts[n] = dict(max_roll=r2(Q[kr], 1), max_pitch=r2(Q[kp], 1), label=LABEL[n])
    dump("slices.json", dict(base=r2(qk, 2), roll=r2(R, 1), pitch=r2(P, 1), exact=r2(ex, 2), lin=r2(lin, 2),
                             nn=r2(nn, 2), pts=pts, table=dict(file="table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz",
                                                               step="x8 y10 z5 roll5 pitch5 yaw5", delta=0.34)))


# --------------------------------------------------------------- tilt cone
def build_cone(runs):
    print("tilt cone")
    tc = np.load("experiments/01_envelopes/results/tilt_cone.npz")
    PHI, ZS, TM = tc["PHI"], tc["ZS"], tc["TM"]

    def tilt_of(q):
        Rm = Rot.from_euler("xyz", np.deg2rad(q[3:])).as_matrix()
        zt = Rm[:, 2]
        return np.rad2deg(np.arccos(np.clip(zt[2], -1, 1))), np.rad2deg(np.arctan2(zt[1], zt[0])) % 360

    def tm_interp(phi, z):
        zi = np.clip(np.interp(-z, -ZS, np.arange(len(ZS))), 0, len(ZS) - 1)
        pp = np.r_[PHI, 360]
        rows = np.c_[TM, TM[:, :1]]
        a = np.array([np.interp(phi, pp, r) for r in rows])
        return np.interp(zi, np.arange(len(ZS)), a)

    moves = {}
    for n, r in runs.items():
        tp = np.array([tilt_of(q) for q in r["Q"]])
        zz = r["Q"][:, 2] / 1e3
        cm = np.array([t - tm_interp(p, z) for (t, p), z in zip(tp, zz)])
        km = int(np.argmax(cm))
        flag = bool(cm.max() > 0)
        moves[n] = dict(label=LABEL[n], tilt=round(float(tp[km, 0]), 1), phi=round(float(tp[km, 1]), 0),
                        z=round(float(zz[km] * 1e3), 0), cone_margin=round(float(cm[km]), 1), flag=flag,
                        x=round(float(r["Q"][km, 0]), 0), correct=flag == (LABEL[n] != "no hit"))
    dump("cone.json", dict(phi=PHI.tolist(), z=r2(ZS * 1e3, 0), tm=r2(TM, 1), margin_mm=3.0, moves=moves,
                           correct=sum(m["correct"] for m in moves.values())))


# --------------------------------------------------------------- filter prototypes
def grad_project(q, iters=6, h=0.5):
    q = np.array(q, dtype=float)
    for _ in range(iters):
        d = clear_q(q)
        if d >= MARGIN:
            break
        g = np.zeros(6)
        for i in range(6):
            e = np.zeros(6)
            e[i] = h
            g[i] = (clear_q(q + e) - clear_q(q - e)) / (2 * h)
        n2 = float(g @ g) or 1e-9
        q = q + (MARGIN - d + 0.2) / n2 * g
    return q


def bisect(anchor, target, iters=10):
    lo, hi = 0.0, 1.0
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        if clear_q(anchor + mid * (target - anchor)) >= MARGIN:
            lo = mid
        else:
            hi = mid
    return anchor + lo * (target - anchor)


def seg_min(a, b, n=8):
    return min(clear_q(a + s * (b - a)) for s in np.linspace(0, 1, n + 1)[1:])


RAMP = 1.0  # release ramp: deviation may shrink by at most 1 unit (mm or deg) per tick (prototype parameter)


def run_filter(QR, mode):
    out = []
    prev = np.zeros(6)
    dev_prev = np.zeros(6)
    for r in QR:
        safe = clear_q(r) >= MARGIN
        if mode == "hold":
            o = r.copy() if safe else prev.copy()
        elif mode == "scale":
            o = r.copy() if safe else bisect(np.zeros(6), r, 12)
        else:  # projection with release ramp
            p = r.copy() if safe else grad_project(r)
            if clear_q(p) < MARGIN:
                p = bisect(prev, p, 10)  # gradient failed: largest safe step from the last output
            dp = p - r
            nprev = np.linalg.norm(dev_prev)
            if nprev > 1e-9 and np.linalg.norm(dp) < nprev:
                ramp = dev_prev * max(0.0, nprev - RAMP) / nprev
                cand = r + ramp
                o = cand if clear_q(cand) >= MARGIN else p
            else:
                o = p
        dev_prev = o - r
        out.append(o)
        prev = o
    return np.array(out)


def build_filter(runs):
    print("filter prototypes (hold / projection + release ramp / scale toward neutral), margin 5 mm")
    res = {}
    for n in ("lonely1", "fear1", "dying1"):
        r = runs[n]
        QR = r["QT"]
        dreq = np.array([clear_q(q) for q in QR])
        modes = {}
        for mode in ("hold", "project", "scale"):
            t0 = time.time()
            O = run_filter(QR, mode)
            dout = np.array([clear_q(q) for q in O])
            dev = O - QR
            mod = np.abs(dev).max(1) > 1e-6
            steps = np.linalg.norm(np.diff(np.r_[QR[:1], O], axis=0), axis=1)
            seg = [seg_min(a, b) for a, b in zip(np.r_[O[:1], O[:-1]], O)]
            # jump when the filter releases (previous tick modified, this one passes the request through)
            rel = [k for k in range(1, len(O)) if mod[k - 1] and not mod[k]]
            jump = max((float(np.linalg.norm(O[k] - O[k - 1])), float(np.linalg.norm(QR[k] - QR[k - 1]))) for k in rel) if rel else (0.0, 0.0)
            modes[mode] = dict(O=r2(O, 2), d=r2(dout), seg=r2(seg),
                               stats=dict(min_out=round(float(dout.min()), 2), min_seg=round(float(min(seg)), 2),
                                          mod_ticks=int(mod.sum()), n=int(len(O)),
                                          max_dev_mm=round(float(np.abs(dev[:, :3]).max()), 1),
                                          max_dev_deg=round(float(np.abs(dev[:, 3:]).max()), 1),
                                          max_step=round(float(steps.max()), 1),
                                          release_jump=round(jump[0], 1), release_jump_req=round(jump[1], 1),
                                          max_step_req=round(float(np.linalg.norm(np.diff(QR, axis=0), axis=1).max()), 1)))
            print(f"  {n:8s} {mode:8s} min out {dout.min():6.2f}  min seg {min(seg):6.2f}  modified {mod.sum():3d}/{len(O)}"
                  f"  max dev {np.abs(dev[:, :3]).max():5.1f} mm {np.abs(dev[:, 3:]).max():5.1f} deg  max step"
                  f" {steps.max():5.1f} (req {np.linalg.norm(np.diff(QR, axis=0), axis=1).max():5.1f})  {time.time()-t0:.1f}s")
        res[n] = dict(label=LABEL[n], t=r2(r["t"], 3), R=r2(QR, 2), d_req=r2(dreq), Q_meas=r2(r["Q"], 2),
                      d_meas=r2([clear_q(q) for q in r["Q"]]), modes=modes)
    dump("filter.json", dict(margin=MARGIN, ramp=RAMP, runs=res))


# --------------------------------------------------------------- segment example (non-convex free space)
def build_segment():
    print("segment example: two safe poses, unsafe straight segment")
    tr = np.load("experiments/01_envelopes/results/trajectories.npz")
    q = tr["q"] * S
    d = tr["gt"][:, 2] * 1e3
    cand = q[(d >= MARGIN) & (d < MARGIN + 6) & (tr["gt"][:, 0] > 0)]
    rng = np.random.default_rng(3)
    best = None
    for _ in range(6000):
        a = cand[rng.integers(len(cand))]
        b = a + rng.uniform(-1, 1, 6) * np.array([15, 15, 15, 20, 20, 20])
        if clear_q(b) < MARGIN:
            continue
        s = np.linspace(0, 1, 21)
        dd = np.array([clear_q(a + k * (b - a)) for k in s])
        if best is None or dd.min() < best[2].min():
            best = (a, b, dd)
    a, b, dd = best
    s = np.linspace(0, 1, 41)
    dd = np.array([clear_q(a + k * (b - a)) for k in s])
    print(f"  ends {dd[0]:.2f} / {dd[-1]:.2f} mm, interior min {dd.min():.2f} mm")
    dump("segment.json", dict(a=r2(a, 2), b=r2(b, 2), s=r2(s, 3), d=r2(dd)))


# =============================================================== library-wide studies
GESTURES = ["success1", "laughing2", "grateful1", "loving1", "surprised1", "amazed1", "downcast1", "fear1",
            "disgusted1", "irritated1", "rage1", "no1", "yes1", "understanding2", "thoughtful2", "uncertain1",
            "welcoming2", "helpful1", "relief1", "calming1", "resigned1", "success2"]
ANCHORS = {"neutral": (0, 0, 0, 0, 0, 0), "face down-left": (0, 0, 0, 0, 10, 20), "face down-right": (0, 0, 0, 0, 10, -20)}


def load_library():
    """experiments/01_envelopes/results/trajectories.npz: every emotion (dataset rev pinned in motions.py) and dance at 50 Hz,
    head pose relative to the rotating body (targets as authored), plus ground truth."""
    tr = np.load("experiments/01_envelopes/results/trajectories.npz")
    q, nid, gt = tr["q"] * S, tr["nid"], tr["gt"]
    lib = {}
    for i, n in enumerate(str(x) for x in tr["names"]):
        m = nid == i
        lib[n] = dict(family="emotion" if n.startswith("emo:") else "dance", Q=q[m], dm=gt[m, 2] * 1e3,
                      ds=gt[m, 1] * 1e3)
    return lib


def load_gestures():
    """Speech gestures as in gestures_eval.py: first 3 s of each emotion, composed onto the tracking anchor."""
    import motions
    from reachy_mini.utils import create_head_pose

    out = {}
    for g in GESTURES:
        t, T, by = motions.load("emo:" + g)
        m = t <= 3.0
        t, T, by = t[m], T[m], by[m]
        for an, (x, y, z, r, p, yw) in ANCHORS.items():
            A = create_head_pose(x, y, z, r, p, yw, degrees=True, mm=True)
            TT = [np.r_[np.c_[A[:3, :3] @ M[:3, :3], A[:3, 3] + M[:3, 3]], [[0, 0, 0, 1]]] for M in T]
            Q = np.array([q_from_pose(to_body_frame(M, b)) for M, b in zip(TT, by)]) * S
            out[f"gesture:{g}|{an}"] = dict(family=f"gesture ({an})", Q=Q, dm=np.array([clear_q(qq) for qq in Q]))
    return out


def tilt_of(q):
    Rm = Rot.from_euler("xyz", np.deg2rad(q[3:])).as_matrix()
    zt = Rm[:, 2]
    return np.rad2deg(np.arccos(np.clip(zt[2], -1, 1))), np.rad2deg(np.arctan2(zt[1], zt[0])) % 360


def cone_table(margin):
    """theta_max(phi, z) from the mesh model at x = y = yaw = 0 (same procedure as tilt_cone.py)."""
    PHI = np.arange(0, 360, 15)
    ZS = np.array([10, 0, -10, -20, -30, -40], dtype=float)

    def pose(theta, phi, z):
        return np.array([0, 0, z, *np.rad2deg(Rot.from_rotvec(np.array([-np.sin(np.deg2rad(phi)), np.cos(np.deg2rad(phi)), 0])
                                                              * np.deg2rad(theta)).as_euler("xyz"))])

    def tmax(phi, z):
        if clear_q(pose(0, phi, z)) < margin:
            return 0.0
        lo, hi = 0.0, 60.0
        for _ in range(20):
            mid = (lo + hi) / 2
            lo, hi = (mid, hi) if clear_q(pose(mid, phi, z)) >= margin else (lo, mid)
        return lo

    return PHI, ZS, np.array([[tmax(p, z) for p in PHI] for z in ZS])


def cone_margin(q, PHI, ZS, TM):
    t, p = tilt_of(q)
    z = q[2]
    zi = np.clip(np.interp(-z, -ZS, np.arange(len(ZS))), 0, len(ZS) - 1)
    rows = np.c_[TM, TM[:, :1]]
    a = np.array([np.interp(p, np.r_[PHI, 360], r) for r in rows])
    return t - np.interp(zi, np.arange(len(ZS)), a), t, p


def axis_limits(margin):
    """Per-axis limits: how far each axis can move alone from neutral before the mesh clearance drops below the margin."""
    lim = {}
    rng = [60, 60, 60, 90, 90, 90]
    for i, k in enumerate(["x", "y", "z", "roll", "pitch", "yaw"]):
        lim[k] = []
        for sgn in (-1, 1):
            e = np.zeros(6)
            e[i] = sgn * rng[i]
            if clear_q(e) >= margin:
                lim[k].append(sgn * rng[i])
                continue
            lo, hi = 0.0, 1.0
            for _ in range(24):
                mid = (lo + hi) / 2
                lo, hi = (mid, hi) if clear_q(e * mid) >= margin else (lo, mid)
            lim[k].append(float(sgn * rng[i] * lo))
    return lim


def build_strategies(lib, runs):
    """Share of library frames each strategy flags (it would block or modify them) at a 5 mm margin, and its
    verdicts on the 13 labelled runs (measured poses)."""
    from envelope import CapsuleProxy

    print("strategies on the full library")
    names = list(lib)
    Q = np.concatenate([lib[n]["Q"] for n in names])
    DM = np.concatenate([lib[n]["dm"] for n in names])
    DS = np.concatenate([lib[n]["ds"] for n in names])
    LQ = {n: runs[n]["Q"] for n in ORDER}  # measured, relative, mm/deg
    lim = axis_limits(MARGIN)
    PHI, ZS, TM5 = cone_table(MARGIN)
    gjk = HullFilter("experiments/01_envelopes/results/plane_head70.npz", "gjk", 0.0, MARGIN, 0.04)
    plane = HullFilter("experiments/01_envelopes/results/plane_head32.npz", "plane", json.load(open("experiments/01_envelopes/results/plane_eval_m5.json"))["plane-32"]["delta"], MARGIN)
    t6 = TableEnvelope("experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz", MARGIN, 0.34, "linear")
    t6n = TableEnvelope("experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz", MARGIN, 0.0, "cellmin")
    t4 = TableEnvelope("experiments/01_envelopes/results/table_mesh_z-roll-pitch-yaw_5-5-5-5.npz", MARGIN, 0.0, "linear")
    cap = CapsuleProxy("experiments/01_envelopes/results/proxy_mesh.npz", MARGIN, 0.0)
    K = ["x", "y", "z", "roll", "pitch", "yaw"]

    def flag_axis(q):
        return any(q[i] < lim[k][0] or q[i] > lim[k][1] for i, k in enumerate(K))

    def P(q):
        return pose_from_q(np.asarray(q) / S)

    cands = {
        "axis": lambda q: flag_axis(q),
        "cone": lambda q: cone_margin(q, PHI, ZS, TM5)[0] > 0,
        "plane": lambda q: plane.clearance(P(q)) < MARGIN,
        "placo": None,  # Placo primitives: exact distance on the simple model (precomputed ground truth)
        "capsule": lambda q: cap.clearance(P(q)) < MARGIN,
        "table6_nn": lambda q: t6n.clearance_q(list(q)) < MARGIN,
        "table6_lin": lambda q: t6.clearance_q(list(q)) < MARGIN,
        "table4": lambda q: t4.clearance_q(list(q)) < MARGIN,
        "gjk": lambda q: gjk.clearance(P(q)) < MARGIN,
        "mesh": None,
    }
    gt_simple = {n: np.array([mesh_simple(qq) for qq in LQ[n]]) for n in ORDER}
    out = {}
    safe = DM >= MARGIN
    for k, f in cands.items():
        t0 = time.time()
        if k == "placo":
            F = DS < MARGIN
            lab = {n: bool(gt_simple[n].min() < MARGIN) for n in ORDER}
        elif k == "mesh":
            F = DM < MARGIN
            lab = {n: bool(min(clear_q(qq) for qq in LQ[n]) < MARGIN) for n in ORDER}
        else:
            F = np.array([f(q) for q in Q])
            lab = {n: bool(any(f(qq) for qq in LQ[n])) for n in ORDER}
        ok = {n: lab[n] == (LABEL[n] != "no hit") for n in ORDER}
        out[k] = dict(flag_share=float(F.mean()), false_unsafe=float((F & safe).sum() / safe.sum()),
                      missed_lib=float((~F & ~safe).sum() / max((~safe).sum(), 1)),
                      labels_ok=int(sum(ok.values())), wrong=[n for n in ORDER if not ok[n]],
                      missed_hits=[n for n in ORDER if LABEL[n] != "no hit" and not lab[n]])
        print(f"  {k:11s} flags {F.mean():6.1%} of frames | false-unsafe {out[k]['false_unsafe']:6.1%} | missed (lib) "
              f"{out[k]['missed_lib']:6.1%} | labels {out[k]['labels_ok']}/13 wrong {out[k]['wrong']}  ({time.time()-t0:.0f}s)")
    # improved cone (tilt_cone_v2.py): variant b (x, y, yaw terms) with the offset fitted on the 6 recorded hits
    if os.path.exists("experiments/01_envelopes/results/tilt_cone_v2.json"):
        v2 = json.load(open("experiments/01_envelopes/results/tilt_cone_v2.json"))
        r = v2["variants"]["b"]["offsets"]["label-fitted"]
        out["cone2"] = dict(flag_share=r["flag_share"], false_unsafe=r["false_unsafe"], missed_lib=r["missed_lib"],
                            labels_ok=r["labels_ok"], wrong=r["missed_hits"] + r["flagged_nohits"], missed_hits=r["missed_hits"],
                            mac_us=v2["variants"]["b"]["mac_us"], delta=r["delta"])
    # cone at 5 mm for the 3D slide: per labelled run, the frame with the largest cone margin
    cone_moves = {}
    for n in ORDER:
        cm = [cone_margin(qq, PHI, ZS, TM5) for qq in LQ[n]]
        k = int(np.argmax([c[0] for c in cm]))
        qk = LQ[n][k]
        q0 = qk.copy()
        q0[0] = q0[1] = 0.0
        cone_moves[n] = dict(q=r2(qk, 2), cone_margin=round(float(cm[k][0]), 1), tilt=round(float(cm[k][1]), 1),
                             phi=round(float(cm[k][2]), 0), d=round(clear_q(qk), 1), d_x0y0=round(clear_q(q0), 1),
                             label=LABEL[n], flag=bool(max(c[0] for c in cm) > 0))
    dump("strategies.json", dict(margin=MARGIN, n_frames=int(len(Q)), n_moves=len(names), mesh_unsafe_share=float((~safe).mean()),
                                 axis_limits={k: r2(v, 1) for k, v in lim.items()},
                                 cone5=dict(phi=PHI.tolist(), z=ZS.tolist(), tm=r2(TM5, 1), moves=cone_moves), res=out,
                                 cone_v2=json.load(open("experiments/01_envelopes/results/tilt_cone_v2.json")) if os.path.exists("experiments/01_envelopes/results/tilt_cone_v2.json") else None))
    return out


_simple = None


def mesh_simple(q):
    global _simple
    if _simple is None:
        _simple = Clearance("simple")
    return _simple(pose_from_q(np.asarray(q) / S)) * 1e3


def build_table_slice():
    """Didactic 2D slice of the 6D table: roll x pitch at table nodes for the other axes."""
    print("table slice")
    t = np.load("experiments/01_envelopes/results/table_mesh_x-y-z-roll-pitch-yaw_8-10-5-5-5-5.npz", allow_pickle=True)
    axes = [np.asarray(a, dtype=float) for a in t["axes"]]
    D = t["D16"]
    base = dict(x=-16.0, y=0.0, z=-15.0, yaw=10.0)
    ix = [int(np.argmin(np.abs(axes[0] - base["x"]))), int(np.argmin(np.abs(axes[1] - base["y"]))),
          int(np.argmin(np.abs(axes[2] - base["z"])))]
    iy = int(np.argmin(np.abs(axes[5] - base["yaw"])))
    nodes = D[ix[0], ix[1], ix[2], :, :, iy].astype(float) * 0.1  # [roll, pitch] in mm
    R = np.arange(-40, 40.01, 1.0)
    ex = np.array([[clear_q([base["x"], base["y"], base["z"], rr, pp, base["yaw"]]) for rr in R] for pp in R])
    # the 4D table (z, roll, pitch, yaw; x and y bounded, worst case over them) on the same slice
    t4 = np.load("experiments/01_envelopes/results/table_mesh_z-roll-pitch-yaw_5-5-5-5.npz", allow_pickle=True)
    a4 = [np.asarray(a, dtype=float) for a in t4["axes"]]
    n4 = t4["D16"][int(np.argmin(np.abs(a4[0] - base["z"]))), :, :, int(np.argmin(np.abs(a4[3] - base["yaw"])))].astype(float) * 0.1
    dump("table_slice.json", dict(base=base, roll_nodes=axes[3].tolist(), pitch_nodes=axes[4].tolist(),
                                  nodes=r2(nodes.T, 1), nodes4=r2(n4.T, 1), roll4=a4[1].tolist(), pitch4=a4[2].tolist(),
                                  bounded4=str(t4["bounded"]), fine=R.tolist(), exact=r2(ex, 2), delta=0.34,
                                  shape=list(D.shape), mb=round(D.size * 2 / 1e6, 1), mb4=round(t4["D16"].size * 2 / 1e6, 2)))


def stats_of(R, O):
    dreq = np.array([clear_q(q) for q in R])
    dout = np.array([clear_q(q) for q in O])
    dev = O - R
    mod = np.abs(dev).max(1) > 1e-6
    seg = [seg_min(a, b) for a, b in zip(np.r_[O[:1], O[:-1]], O)]
    return dreq, dout, np.array(seg), mod, dev


def build_library_study(lib, gest):
    print("library-wide prototype filter (projection + ramp, 5 mm)")
    rows, keep = [], {}
    allm = {**lib, **gest}
    t0 = time.time()
    for n, m in allm.items():
        R = m["Q"]
        O = run_filter(R, "project")
        dreq, dout, seg, mod, dev = stats_of(R, O)
        rows.append(dict(name=n, family=m["family"], n=int(len(R)), mod=int(mod.sum()), share=float(mod.mean()),
                         dev_mm=round(float(np.abs(dev[:, :3]).max()), 1), dev_deg=round(float(np.abs(dev[:, 3:]).max()), 1),
                         min_req=round(float(dreq.min()), 1), min_out=round(float(dout.min()), 2),
                         min_seg=round(float(seg.min()), 2)))
        keep[n] = (R, O, dreq, dout)
    print(f"  {len(rows)} moves in {time.time()-t0:.0f}s")
    fam = {}
    for r in rows:
        f = fam.setdefault(r["family"], dict(moves=0, touched=0, ticks=0, mod=0))
        f["moves"] += 1
        f["touched"] += int(r["mod"] > 0)
        f["ticks"] += r["n"]
        f["mod"] += r["mod"]
    for k, f in fam.items():
        print(f"  {k:28s} moves {f['moves']:3d} touched {f['touched']:3d}  ticks modified {f['mod']/f['ticks']:6.2%}")
    lib_rows = [r for r in rows if r["family"] in ("emotion", "dance")]
    pooled = dict(ticks=sum(r["n"] for r in lib_rows), mod=sum(r["mod"] for r in lib_rows))
    # before/after data for the most affected moves (25 Hz)
    feat = ["emo:fear1", "emo:dying1", "emo:lonely1", "dance:headbanger_combo"]
    view = {}
    for n in dict.fromkeys([r["name"] for r in rows if r["mod"] > 0] + [f for f in feat if f in keep]):
        R, O, dreq, dout = keep[n]
        sl = slice(None, None, 2)
        view[n] = dict(R=r2(R[sl], 1), O=r2(O[sl], 1), d_req=r2(dreq[sl], 1), d_out=r2(dout[sl], 1), dt=0.04)
    dump("library_study.json", dict(margin=MARGIN, ramp=RAMP, rows=rows, families=fam, pooled=pooled, view=view))
    return rows


def build_library_export(lib):
    """Library trajectories for the sandbox player (25 Hz, relative pose mm/deg)."""
    out = {n: dict(family=m["family"], dt=0.04, Q=r2(m["Q"][::2], 1), d=r2(m["dm"][::2], 1)) for n, m in lib.items()}
    dump("library.json", out)


# --------------------------------------------------------------- animation checker (A5) examples
def load_move_full(name):
    """t, world head poses, body yaw, antennas and the dataset fields for one emotion or dance (50 Hz)."""
    import motions

    kind, n = name.split(":", 1)
    if kind == "emo":
        d = json.load(open(os.path.join(motions.emotions_dir(), n + ".json")))
        t0 = np.array(d["time"])
        ts = np.arange(t0[0], t0[-1], 0.02)
        idx = np.clip(np.searchsorted(t0, ts), 0, len(t0) - 1)
        st = [d["set_target_data"][i] for i in idx]
        T = np.array([s["head"] for s in st], dtype=float)
        by = np.array([s.get("body_yaw", 0.0) for s in st], dtype=float)
        ant = [s.get("antennas") for s in st]
        extra = [{k: v for k, v in s.items() if k not in ("head", "antennas", "body_yaw")} for s in st]
        return ts - ts[0], T, by, ant, extra, d.get("description", "")
    from reachy_mini_dances_library.dance_move import DanceMove

    mv = DanceMove(n)
    ts = np.arange(0, mv.duration * 4, 0.02)
    ev = [mv.evaluate(t) for t in ts]
    return ts, np.array([e[0] for e in ev]), np.array([float(e[2]) for e in ev]), [np.asarray(e[1]).tolist() for e in ev], \
        [{} for _ in ev], f"dance {n} (4 cycles, default parameters)"


def smooth_correction(R, O, sigma=4.0, passes=6):
    """Smooth the deviation O - R with a Gaussian (sigma in ticks), then re-project the ticks that the smoothing
    made unsafe. Prototype only."""
    k = np.arange(-int(3 * sigma), int(3 * sigma) + 1)
    w = np.exp(-0.5 * (k / sigma) ** 2)
    w /= w.sum()
    dev = O - R
    for _ in range(passes):
        pad = np.pad(dev, ((len(k) // 2, len(k) // 2), (0, 0)), mode="edge")
        ds = np.stack([np.convolve(pad[:, j], w, mode="valid") for j in range(6)], 1)
        C = R + ds
        bad = [i for i, q in enumerate(C) if clear_q(q) < MARGIN]
        if not bad:
            return C
        for i in bad:
            p = grad_project(C[i])
            if clear_q(p) < MARGIN:
                p = O[i]
            ds[i] = p - R[i]
        dev = ds
    C = R + dev
    for i, q in enumerate(C):
        if clear_q(q) < MARGIN:
            C[i] = O[i]
    return C


def build_checker():
    print("animation checker examples")
    os.makedirs(os.path.join(HERE, "assets", "export"), exist_ok=True)
    out = {}
    for name in ["emo:dying1", "emo:helpful1", "dance:headbanger_combo"]:
        t, T, by, ant, extra, desc = load_move_full(name)
        R = np.array([q_from_pose(to_body_frame(M, b)) for M, b in zip(T, by)]) * S
        O = run_filter(R, "project")
        C = smooth_correction(R, O)
        dreq = np.array([clear_q(q) for q in R])
        dO = np.array([clear_q(q) for q in O])
        dC = np.array([clear_q(q) for q in C])
        segC = np.array([seg_min(a, b) for a, b in zip(np.r_[C[:1], C[:-1]], C)])
        risky = dreq < MARGIN
        spans, k = [], 0
        while k < len(risky):
            if risky[k]:
                j = k
                while j + 1 < len(risky) and risky[j + 1]:
                    j += 1
                spans.append([round(float(t[k]), 2), round(float(t[j]), 2), round(float(dreq[k:j + 1].min()), 1)])
                k = j + 1
            else:
                k += 1
        acc = lambda X: float(np.linalg.norm(np.diff(X, 2, axis=0), axis=1).max())  # noqa: E731
        st = dict(n=int(len(R)), risky=int(risky.sum()), spans=spans, min_req=round(float(dreq.min()), 1),
                  min_filtered=round(float(dO.min()), 2), min_corrected=round(float(dC.min()), 2),
                  min_seg_corrected=round(float(segC.min()), 2),
                  dev_mm=round(float(np.abs(C - R)[:, :3].max()), 1), dev_deg=round(float(np.abs(C - R)[:, 3:].max()), 1),
                  acc_req=round(acc(R), 2), acc_filtered=round(acc(O), 2), acc_corrected=round(acc(C), 2))
        print(f"  {name}: {st}")
        # dataset-format export of the corrected trajectory (world head pose = Rz(body_yaw) @ relative pose)
        sd = []
        for q, b, a, e in zip(C, by, ant, extra):
            Rz = np.eye(4)
            Rz[:3, :3] = Rot.from_euler("z", b).as_matrix()
            Tw = Rz @ pose_from_q(q / S)
            rec = {"head": np.round(Tw, 6).tolist(), "antennas": a, "body_yaw": float(b)}
            rec.update(e)
            sd.append(rec)
        fn = name.replace(":", "_") + "_corrected.json"
        json.dump({"description": f"[corrected by the prototype checker, margin {MARGIN} mm, not validated on a robot] {desc}",
                   "time": r2(t, 3), "set_target_data": sd}, open(os.path.join(HERE, "assets", "export", fn), "w"))
        sl = slice(None, None, 2)
        out[name] = dict(t=r2(t[sl], 2), R=r2(R[sl], 1), O=r2(O[sl], 1), C=r2(C[sl], 1), d_req=r2(dreq[sl], 1),
                         d_filtered=r2(dO[sl], 1), d_corrected=r2(dC[sl], 1), stats=st, export=f"assets/export/{fn}")
    dump("checker.json", out)


def main():
    t0 = time.time()
    build_geometry()
    runs = load_runs()
    _, presets = build_runs(runs)
    build_validation(presets)
    build_cone(runs)
    build_slices(runs)
    build_segment()
    build_filter(runs)
    lib = load_library()
    build_strategies(lib, runs)
    build_table_slice()
    gest = load_gestures()
    build_library_study(lib, gest)
    build_library_export(lib)
    build_checker()
    from reachy_mini.reachy_mini import SLEEP_HEAD_POSE

    meta = dict(reachy_mini=_ver(), margin=MARGIN, sleep_q=r2(q_from_pose(SLEEP_HEAD_POSE) * S, 2),
                sleep_clearance=round(mesh(SLEEP_HEAD_POSE) * 1e3, 2), neutral_clearance=round(mesh(np.eye(4)) * 1e3, 2),
                built=time.strftime("%Y-%m-%d %H:%M"))
    dump("meta.json", meta)
    # measured costs, copied as is (experiments/01_envelopes/results/bench_mac.json, experiments/01_envelopes/results/bench_robot.json)
    pe = json.load(open("experiments/01_envelopes/results/plane_eval_m5.json"))
    dump("bench.json", dict(mac=json.load(open("experiments/01_envelopes/results/bench_mac.json")), robot=json.load(open("experiments/01_envelopes/results/bench_robot.json")),
                            plane_eval_mac_us={k: v["mac_us"] for k, v in pe.items() if isinstance(v, dict) and "mac_us" in v}))
    print(f"done in {time.time()-t0:.0f} s")


if __name__ == "__main__":
    main()
