"""Slide "Collision model, part 2": a to-scale front section of the shell lip, the head and rods 2 and 5.

Offline only: reads a recorded log and Pollen's meshes, never talks to the robot or the daemon.

* Pose: the closest approach of rod 2 to the left lip in run 20261217-224127_side_to_side_sway_off, measured
  head pose, rods placed through the daemon's IK of it (``experiments/06_rods/results/rod_retest.json``, ``measured_ik``:
  c = 3.09 mm at t = 6.72 s; docs/stewart_rods.md, "Filter v2 retest").
* Rods: ``reachy_collision.rods`` (85 mm between ball centres, 2.5 mm shaft radius, 6 mm sockets, 40 mm horns).
* c: ``reachy_collision.rod_lip`` (centre-line distance from the rod to the lip / rim band).
* Shell: Pollen's visual ``body_top_3dprint.stl`` cut by the front plane (body y-z) through rod 2's closest
  lip point. Head: the study's hull of Pollen's visual head parts (``geometry.exact_head_hull``), same plane.
* Rule: ``reachy_collision/filter_v2_config.json`` (rod 2: static 0, cap 8 mm, tau 0.15 s, v0 20 mm/s,
  margin 0.3 mm).

    PYTHONPATH=. HF_HUB_OFFLINE=1 python presentation/tools/rods_section.py [--log path/to/run.jsonl]

Writes presentation/assets/rods_section.svg.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "experiments/06_rods"))

RUN = "20261217-224127_side_to_side_sway_off"
OUT = ROOT / "presentation/assets/rods_section.svg"

# palette of presentation/assets/css/style.css
INK, SOFT, DIM, RULE, RULE2 = "#fff", "#c9c9c9", "#8a8a8a", "#2a2a2a", "#4a4a4a"
SAGE, AMBER, TERRA = "#6ea37c", "#d9a441", "#c96a45"
MONO = "ui-monospace, 'SF Mono', Menlo, Consolas, monospace"


def find_log(arg: str | None) -> Path:
    cands = [Path(arg)] if arg else [ROOT / f"logs/ui/{RUN}.jsonl", ROOT.parent / f"reachy_mini_collisions_study/logs/ui/{RUN}.jsonl"]
    for c in cands:
        if c.exists():
            return c
    raise SystemExit(f"log not found: {[str(c) for c in cands]} (pass --log)")


def shell_triangles() -> np.ndarray:
    """Pollen's visual body_top_3dprint mesh in the body_down (shell) frame, (n, 3, 3) [mm]."""
    from reachy_collision._coal import coal
    from reachy_collision.geometry import urdf_T
    from reachy_collision.rods import _urdf_path

    root = ET.parse(_urdf_path()).getroot()
    link = next(l for l in root.findall("link") if l.get("name") == "body_down_3dprint")
    for v in link.findall("visual"):
        g = v.find("geometry/mesh")
        if g is not None and g.get("filename").split("/")[-1] == "body_top_3dprint.stl":
            o = v.find("origin")
            T = urdf_T([float(x) for x in o.get("xyz").split()], [float(x) for x in o.get("rpy").split()])
            break
    src = coal.MeshLoader().load(os.path.join(os.path.dirname(_urdf_path()), "assets/body_top_3dprint.stl"), np.ones(3))
    V = (np.array(src.vertices()) @ T[:3, :3].T + T[:3, 3]) * 1e3
    F = np.array([[t[0], t[1], t[2]] for t in (src.tri_indices(i) for i in range(src.num_tris))])
    return V[F]


def slice_tris(P: np.ndarray, y0: float) -> np.ndarray:
    """Segments (m, 2, 3) where the triangles P cross the plane y = y0."""
    s = P[:, :, 1] - y0
    segs = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        m = s[:, a] * s[:, b] < 0
        t = s[:, a] / np.where(m, s[:, a] - s[:, b], 1.0)
        X = P[:, a] + t[:, None] * (P[:, b] - P[:, a])
        segs.append(np.where(m[:, None], X, np.nan))
    S = np.stack(segs, axis=1)  # (n, 3 edges, 3)
    two = np.sum(~np.isnan(S[:, :, 0]), axis=1) == 2
    return np.array([s_[~np.isnan(s_[:, 0])] for s_ in S[two]])


def chain(segs: np.ndarray, tol: float = 1e-4) -> list[np.ndarray]:
    """Join segments into polylines (closed loops for a closed mesh)."""
    key = lambda p: (round(p[0] / tol), round(p[1] / tol))
    adj: dict = {}
    for i, (a, b) in enumerate(segs):
        adj.setdefault(key(a), []).append((i, 1))
        adj.setdefault(key(b), []).append((i, 0))
    used = np.zeros(len(segs), bool)
    loops = []
    for i in range(len(segs)):
        if used[i]:
            continue
        used[i] = True
        pts = [segs[i][0], segs[i][1]]
        while True:
            nxt = next(((j, e) for j, e in adj.get(key(pts[-1]), []) if not used[j]), None)
            if nxt is None:
                break
            j, e = nxt
            used[j] = True
            pts.append(segs[j][e])
        loops.append(np.array(pts))
    return loops


def hull2d(p: np.ndarray) -> np.ndarray:
    from scipy.spatial import ConvexHull

    return p[ConvexHull(p).vertices]


def head_section(X: np.ndarray, hull_v: np.ndarray, y0: float) -> np.ndarray:
    """Section of the head hull (xl_330 vertices, posed by the shell-frame head transform X) at y = y0 [mm]."""
    from scipy.spatial import ConvexHull

    from reachy_collision.geometry import T_HEAD_XL

    M = X @ T_HEAD_XL
    V = (hull_v @ M[:3, :3].T + M[:3, 3]) * 1e3
    tris = V[ConvexHull(V).simplices]
    segs = slice_tris(tris, y0)
    return hull2d(segs.reshape(-1, 3)[:, [0, 2]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log")
    args = ap.parse_args()

    from reachy_collision.geometry import exact_head_hull
    from reachy_collision.rod_lip import RodLip
    from reachy_collision.rods import HORN_LENGTH, HORN_Z, R_SHAFT, R_SOCKET
    from rod_retest import frames

    ref = next(r for r in json.loads((ROOT / "experiments/06_rods/results/rod_retest.json").read_text()) if r["run"] == RUN)
    c_ref, rod_ref, t_ref = ref["measured_ik"]["lip"]
    assert rod_ref == 2
    cfg = json.loads((ROOT / "reachy_collision/filter_v2_config.json").read_text())
    rule = {k: cfg[k][1] for k in ("rod_static_mm", "rod_cap_mm", "rod_tau_s", "rod_vcap_mm_s", "rod_margin_mm")}

    L = RodLip()
    T = next(Tm for t, Tm, _, _ in frames(find_log(args.log)) if abs(t - t_ref) < 1e-9)
    q = L.kin.ik(T, 0.0)[1:]
    cen, az, C, E = L.per_rod(T, q)
    assert abs(cen[1] - c_ref) < 0.01, (cen[1], c_ref)
    low, top, fr = L.rods.ends(T, q)
    q0 = L.kin.ik(np.eye(4), 0.0)[1:]
    low0, top0, _ = L.rods.ends(np.eye(4), q0)
    X, X0 = L.rods.head_in_bd(T), L.rods.head_in_bd(np.eye(4))
    C, E, low, top, low0, top0 = (a * 1e3 for a in (C, E, low, top, low0, top0))
    y0 = E[1, 1]  # section plane: shell y (= body x) of rod 2's closest lip point
    head_y = T[1, 3] * 1e3
    horns = [(F[:3, :3] @ np.array([0, 0, HORN_Z]) + F[:3, 3]) * 1e3 for F in fr], \
            [(F[:3, :3] @ np.array([HORN_LENGTH, 0, HORN_Z]) + F[:3, 3]) * 1e3 for F in fr]
    hv = exact_head_hull().vertices
    head = head_section(X, hv, y0)
    head0 = head_section(X0, hv, y0)
    shell = chain(slice_tris(shell_triangles(), y0))

    # front view: horizontal = body y = -shell x (robot's left on the viewer's right), vertical = z [mm]
    W, H = 520, 400
    s = 2.3  # px per mm
    u0, z0 = -86.0, 198.0  # body y, z at the top-left corner
    uz = lambda p: np.array([-p[0], p[-1]])  # shell (x, [y,] z) -> (u, z)
    P = lambda p: (round((p[0] - u0) * s, 2), round((z0 - p[1]) * s, 2))
    path = lambda pts, close=False: "M" + " L".join(f"{x},{y}" for x, y in map(P, pts)) + (" Z" if close else "")
    shaft_px = 2 * R_SHAFT * 1e3 * s
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
         f'font-family="{MONO}" font-size="11">',
         f'<rect x="0.5" y="0.5" width="{W - 1}" height="{H - 1}" rx="14" fill="#070707" stroke="{RULE}"/>',
         f'<clipPath id="v"><rect x="1" y="1" width="{W - 2}" height="{H - 2}" rx="13"/></clipPath>',
         '<g clip-path="url(#v)">']

    def text(x, y, t, fill=DIM, anchor="start", size=None):
        fs = f' font-size="{size}"' if size else ""
        o.append(f'<text x="{x:.1f}" y="{y:.1f}" fill="{fill}" text-anchor="{anchor}"{fs}>{t}</text>')

    def at(u, z):
        return P((u, z))

    shell_uz = [np.c_[-l[:, 0], l[:, 2]] for l in shell]
    o.append(f'<path d="{" ".join(path(l, True) for l in shell_uz)}" fill="#1c1c1c" stroke="{RULE2}" fill-rule="evenodd"/>')
    # neutral pose ghost: head outline and rods 2, 5 centre lines
    o.append(f'<path d="{path(np.c_[-head0[:, 0], head0[:, 1]], True)}" fill="none" stroke="{RULE2}" stroke-dasharray="3 3"/>')
    for i in (1, 4):
        o.append(f'<path d="{path([uz(low0[i]), uz(top0[i])])}" stroke="{RULE2}" stroke-dasharray="3 3"/>')
    # head at the pose, and its sideways shift from neutral
    o.append(f'<path d="{path(np.c_[-head[:, 0], head[:, 1]], True)}" fill="#101010" stroke="{SOFT}" stroke-width="1.2"/>')
    x0_, y_ = at(0, 172)
    x1_, _ = at(head_y, 172)
    o.append(f'<path d="M{x0_},{y_} L{x1_ - 5},{y_}" stroke="{SOFT}"/><path d="M{x1_},{y_} l-6,-3.5 v7 Z" fill="{SOFT}"/>')
    o.append(f'<path d="M{x0_},{y_ - 5} v10" stroke="{RULE2}"/>')
    text(*at(2, 177), f"y +{head_y:.1f} mm", SOFT)
    text(*at(8, 186), "head", SOFT, size=12)
    text(38, 22, "neutral pose", DIM)
    text(38, 36, "(dashed)", DIM)
    # horns, rods (drawn 5 mm wide: the shaft), ball joints
    for i, col in ((4, SAGE), (1, AMBER)):
        hub, tip = horns[0][i], horns[1][i]
        o.append(f'<path d="{path([uz(hub), uz(tip)])}" stroke="#5a5a5a" stroke-width="{4.7 * s:.1f}" stroke-linecap="round"/>')
        x, y = P(uz(hub))
        o.append(f'<circle cx="{x}" cy="{y}" r="2.5" fill="#8a8a8a"/>')
        o.append(f'<path d="{path([uz(low[i]), uz(top[i])])}" stroke="{col}" stroke-width="{shaft_px:.2f}"/>')
        for b in (low[i], top[i]):
            x, y = P(uz(b))
            o.append(f'<circle cx="{x}" cy="{y}" r="{R_SOCKET * 1e3 * s:.2f}" fill="#070707" stroke="{col}" stroke-width="1.5"/>')
    o.append(f'<path d="{path([uz(low[1]), uz(top[1])])}" stroke="#070707" stroke-width="0.8" stroke-dasharray="4 2"/>')
    tx, ty = P(uz(top[1]))
    text(tx + 16, ty + 4, "rod 2", AMBER, size=12)
    text(162, 242, "rod 5", SAGE, size=12)
    text(162, 256, f"{cen[4]:.0f} mm from its lip", DIM)
    text(*at(-36, 52), "horn", DIM)
    bx_, by_ = P(uz(top[4]))
    text(bx_ - 18, by_ + 4, "ball joint", DIM, "end")
    lx, ly = P(uz(L.lip[int(round(az[4])) % 360] * 1e3))
    text(lx - 12, ly - 24, "shell lip", DIM)
    text(lx - 12, ly - 11, "(section)", DIM)
    text(34, 390, "front view \u00b7 robot\u2019s left \u2192", DIM, size=10)
    # the contact point and its detail
    ex, ey = P(uz(E[1]))
    o.append(f'<circle cx="{ex}" cy="{ey}" r="2.6" fill="{TERRA}"/>')
    o.append(f'<circle cx="{ex}" cy="{ey}" r="11" fill="none" stroke="{INK}" stroke-opacity="0.6"/>')
    ix, iy, iw, ih = 392.0, 150.0, 118.0, 150.0
    o.append(f'<path d="M{ex + 11},{ey} L{ix},{iy + ih / 2}" stroke="{INK}" stroke-opacity="0.6"/>')
    o.append("</g>")

    # detail: 10 px per mm around rod 2 at the lip
    k = 10.0
    m = 0.5 * (uz(C[1]) + uz(E[1])) + np.array([-1.0, -1.5])
    Q = lambda p: (round(ix + iw / 2 + (p[0] - m[0]) * k, 2), round(iy + ih / 2 - (p[1] - m[1]) * k, 2))
    qpath = lambda pts, close=False: "M" + " L".join(f"{x},{y}" for x, y in map(Q, pts)) + (" Z" if close else "")
    o.append(f'<clipPath id="d"><rect x="{ix}" y="{iy}" width="{iw}" height="{ih}" rx="8"/></clipPath>')
    o.append(f'<rect x="{ix}" y="{iy}" width="{iw}" height="{ih}" rx="8" fill="#070707" stroke="{RULE2}"/>')
    o.append('<g clip-path="url(#d)">')
    o.append(f'<path d="{" ".join(qpath(l, True) for l in shell_uz)}" fill="#1c1c1c" stroke="#6a6a6a" fill-rule="evenodd"/>')
    a, b = uz(low[1]), uz(top[1])
    d = (b - a) / np.linalg.norm(b - a)
    n = np.array([d[1], -d[0]])
    o.append(f'<path d="{qpath([a, b])}" stroke="{AMBER}" stroke-opacity="0.28" stroke-width="{2 * R_SHAFT * 1e3 * k:.1f}"/>')
    for sgn in (1, -1):
        e = n * sgn * R_SHAFT * 1e3
        o.append(f'<path d="{qpath([a + e, b + e])}" stroke="{AMBER}" stroke-width="1.3"/>')
    o.append(f'<path d="{qpath([a, b])}" stroke="{AMBER}" stroke-dasharray="4 3"/>')
    cq, eq = Q(uz(C[1])), Q(uz(E[1]))
    o.append(f'<path d="M{cq[0]},{cq[1]} L{eq[0]},{eq[1]}" stroke="{INK}" stroke-width="1.8"/>')
    o.append(f'<circle cx="{cq[0]}" cy="{cq[1]}" r="2" fill="{INK}"/><circle cx="{eq[0]}" cy="{eq[1]}" r="3.2" fill="{TERRA}"/>')
    o.append("</g>")
    text(ix + iw - 22, iy + ih - 8, "lip", TERRA, "end")
    o.append(f'<path d="M{ix + 8},{iy + 12} h{2 * k}" stroke="{SOFT}" stroke-width="2"/>')
    text(ix + 8 + k, iy + 26, "2 mm", SOFT, "middle", 10)
    ty = iy + ih + 16
    text(ix, ty, f"c = {cen[1]:.2f} mm", INK, size=12)
    text(ix, ty + 15, "centre line \u2192 crest", DIM, size=10)
    text(ix, ty + 29, f"radius 2.5 \u2192 gap {cen[1] - R_SHAFT * 1e3:.1f}", DIM, size=10)
    # 10 mm scale bar
    bx, by = 400.0, 382.0
    o.append(f'<path d="M{bx},{by} h{10 * s}" stroke="{SOFT}" stroke-width="2"/><path d="M{bx},{by - 4} v8 M{bx + 10 * s},{by - 4} v8" stroke="{SOFT}"/>')
    text(bx + 10 * s + 6, by + 4, "10 mm", SOFT)
    o.append("</svg>")
    OUT.write_text("\n".join(o) + "\n")
    print(f"c = {cen[1]:.2f} mm (ref {c_ref:.2f}), head y {head_y:.1f} mm, plane body x = {y0:.1f} mm, "
          f"rod lengths {np.linalg.norm(top - low, axis=1).round(2)}, rule {rule}")
    print(f"section plane {T[0, 3] * 1e3 - y0:.1f} mm behind the head centre; rod 5 c = {cen[4]:.1f} mm")


if __name__ == "__main__":
    main()
