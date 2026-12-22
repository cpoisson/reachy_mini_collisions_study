"""Upper-lip check (#56): per azimuth about the shell axis (x = y = 0), the point of the shell surface closest to
the axis in the top band, compared with the rod-lip table (row 0 = innermost within 8 mm of the crest); a
periodic cubic B-spline fitted to the lip; one straight line per azimuth fitted to the inner wall (the table's
rows, anchored at the lip). Figures, including the sections at true scale for checking on the physical shell
(sections_1to1.pdf, print at 100 %). Run from the study repo root:
  HF_HUB_OFFLINE=1 python experiments/06_rods/lip_check.py   (needs matplotlib)
"""
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
from scipy.interpolate import splev, splprep

sys.path.insert(0, os.getcwd())
from reachy_collision._coal import coal  # noqa: E402
from reachy_collision.geometry import urdf_T  # noqa: E402
from reachy_collision.rod_lip import lip_table  # noqa: E402
from reachy_collision.rods import _urdf_path  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results", "lip_check")
TOP_MM = 30.0  # search depth below the local crest
STEP = 0.5  # deg


def shell_triangles():
    root = ET.parse(_urdf_path()).getroot()
    link = next(l for l in root.findall("link") if l.get("name") == "body_down_3dprint")
    for v in link.findall("visual"):
        g = v.find("geometry/mesh")
        if g is not None and g.get("filename").split("/")[-1] == "body_top_3dprint.stl":
            o = v.find("origin")
            T = urdf_T([float(x) for x in o.get("xyz").split()], [float(x) for x in o.get("rpy").split()])
            path = os.path.join(os.path.dirname(_urdf_path()), "assets", "body_top_3dprint.stl")
            break
    src = coal.MeshLoader().load(path, np.ones(3))
    V = np.array(src.vertices()) @ T[:3, :3].T + T[:3, 3]
    F = np.array([[t[0], t[1], t[2]] for t in (src.tri_indices(i) for i in range(src.num_tris))])
    return V, F


def section(P, deg):
    """Half-plane section at azimuth deg: segments (m, 2, 3), radius along the azimuth (m, 2)."""
    th = math.radians(deg)
    n = np.array([-math.sin(th), math.cos(th), 0.0])
    u = np.array([math.cos(th), math.sin(th), 0.0])
    s = P @ n
    cross = np.full((len(P), 3, 3), np.nan)
    for e, (a, b) in enumerate(((0, 1), (1, 2), (2, 0))):
        m = s[:, a] * s[:, b] < 0
        t = s[m, a] / (s[m, a] - s[m, b])
        cross[m, e] = P[m, a] + t[:, None] * (P[m, b] - P[m, a])
    two = np.sum(~np.isnan(cross[:, :, 0]), axis=1) == 2
    seg = np.array([c[~np.isnan(c[:, 0])] for c in cross[two]])
    rr = seg @ u
    keep = np.all(rr > 0, axis=1)
    return seg[keep], rr[keep]


def main():
    os.makedirs(OUT, exist_ok=True)
    V, F = shell_triangles()
    P = V[F]
    degs = np.arange(0, 360, STEP)
    rows = []
    sections = {}
    for d in degs:
        seg, rr = section(P, d)
        zz = seg[:, :, 2]
        crest = zz.max()
        band = zz >= crest - TOP_MM * 1e-3
        i = np.argmin(np.where(band, rr, np.inf))
        p = seg.reshape(-1, 3)[i]
        rows.append((d, crest * 1e3, rr.reshape(-1)[i] * 1e3, p[2] * 1e3, (crest - p[2]) * 1e3, *(p * 1e3)))
        if d in (0, 45, 90, 135, 180, 225, 270, 315):
            sections[d] = (rr * 1e3, zz * 1e3)
    A = np.array(rows)  # deg, crest_z, r_min, z_at_rmin, depth, x, y, z

    # the study's table, row 0 (lip, innermost within 8 mm) and min over all 26 rows
    L = lip_table() * 1e3
    r_tab = np.hypot(L[..., 0], L[..., 1])
    r0 = r_tab[:, 0]
    rmin_rows = np.nanmin(r_tab, axis=1)
    A1 = A[::int(1 / STEP)]  # integer degrees
    d_row0 = r0 - A1[:, 2]  # > 0: the table's lip is outside the innermost point (misses some surface)
    d_rows = rmin_rows - A1[:, 2]

    # periodic cubic B-spline through the lip (row 0), parameter = azimuth
    lip = L[:, 0]
    res = {}
    for s_mm2 in (0.0, 0.05, 0.5):
        tck, u = splprep(lip.T, u=np.radians(np.arange(360)), per=1, k=3, s=s_mm2 * 360)
        fine = np.array(splev(np.linspace(0, 2 * np.pi, 3600, endpoint=False), tck)).T
        # distance of each table point to the fine spline polyline (approx.)
        dist = np.min(np.linalg.norm(lip[:, None, :] - fine[None, :, :], axis=2), axis=1)
        r_sp = np.hypot(*np.array(splev(u, tck))[:2])
        res[s_mm2] = dict(n_ctrl=len(tck[1][0]) - 3, max_dev_mm=float(dist.max()),
                          max_outward_mm=float(np.max(r_sp - np.hypot(lip[:, 0], lip[:, 1]))))

    # one straight line per azimuth for the inner wall: least squares on r(z) through the table's rows,
    # anchored at the lip (row 0); error = line - mesh radius (> 0: the line lies outside the mesh, optimistic)
    r_tab_all, z_tab = r_tab, L[..., 2]
    line_max, line_out = [], []
    for d in range(360):
        m = np.isfinite(r_tab_all[d])
        rr, zz = r_tab_all[d, m], z_tab[d, m]
        dz = zz - zz[0]
        b = np.sum(dz[1:] * (rr[1:] - rr[0])) / np.sum(dz[1:] ** 2)
        e = rr[0] + b * dz - rr
        line_max.append(np.abs(e).max())
        line_out.append(max(0.0, e.max()))
    line_max, line_out = np.array(line_max), np.array(line_out)

    worst = int(np.argmax(A[:, 4]))
    summary = dict(
        top_band_mm=TOP_MM,
        crest_z_mm=dict(min=float(A[:, 1].min()), max=float(A[:, 1].max())),
        innermost_r_mm=dict(min=float(A[:, 2].min()), max=float(A[:, 2].max())),
        innermost_depth_below_crest_mm=dict(p50=float(np.median(A[:, 4])), max=float(A[:, 4].max()),
                                            at_deg=float(A[worst, 0]),
                                            deg_deeper_than_8mm=int(np.sum(A[:, 4] > 8)) * STEP),
        table_row0_minus_innermost_mm=dict(max=float(np.nanmax(d_row0)), at_deg=int(np.nanargmax(d_row0))),
        table_all_rows_minus_innermost_mm=dict(max=float(np.nanmax(d_rows)), at_deg=int(np.nanargmax(d_rows))),
        axis_offset_mm=dict(x=float(np.mean(A[:, 5])), y=float(np.mean(A[:, 6]))),
        spline_on_row0=res,
        wall_one_line_per_azimuth_mm=dict(
            note="largest |line - mesh| per azimuth over the table's rows; outward = line outside the mesh",
            p50=float(np.median(line_max)), max=float(line_max.max()), at_deg=int(np.argmax(line_max)),
            max_outward=float(line_out.max()), outward_at_deg=int(np.argmax(line_out))),
    )
    json.dump(summary, open(f"{OUT}/summary.json", "w"), indent=1)
    np.savetxt(f"{OUT}/innermost.csv", A, delimiter=",", fmt="%.3f",
               header="deg,crest_z_mm,r_min_mm,z_at_rmin_mm,depth_below_crest_mm,x_mm,y_mm,z_mm")
    print(json.dumps(summary, indent=1))

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    ax[0].plot(A[:, 0], A[:, 2], label="innermost, top 30 mm")
    ax[0].plot(np.arange(360), r0, "--", label="table row 0 (lip, top 8 mm)")
    ax[0].set_ylabel("radius from axis [mm]")
    ax[0].legend()
    ax[1].plot(A[:, 0], A[:, 1], label="crest z")
    ax[1].plot(A[:, 0], A[:, 3], label="z of the innermost point")
    ax[1].set_ylabel("z [mm]")
    ax[1].set_xlabel("azimuth [deg] (90 front, 270 back, shell frame)")
    ax[1].legend()
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(f"{OUT}/unrolled.png", dpi=110)

    fig, ax = plt.subplots(figsize=(7, 7))
    sc = ax.scatter(A[:, 5], A[:, 6], c=A[:, 4], s=6, cmap="viridis")
    fig.colorbar(sc, label="depth below the crest [mm]")
    ax.plot(lip[:, 0], lip[:, 1], "r-", lw=0.6, label="table row 0")
    for d in (0, 90, 180, 270):
        ax.annotate(f"{d}°", (1.15 * A[int(d / STEP), 5], 1.15 * A[int(d / STEP), 6]), ha="center")
    ax.plot(0, 0, "k+")
    ax.set_aspect("equal")
    ax.set_title("Top view: innermost point per azimuth")
    ax.legend()
    fig.savefig(f"{OUT}/top_view.png", dpi=110)

    fig, axs = plt.subplots(2, 4, figsize=(16, 8))
    for a, (d, (rr, zz)) in zip(axs.flat, sections.items()):
        for s, z in zip(rr, zz):
            a.plot(s, z, "k-", lw=0.7)
        k = int(d / STEP)
        a.plot(A[k, 2], A[k, 3], "ro", label="innermost (top 30)")
        a.plot(r0[int(d)], L[int(d), 0, 2], "bx", ms=9, label="table row 0")
        a.axhline(A[k, 1] - 8, color="b", lw=0.4, ls=":")
        a.axhline(A[k, 1] - 30, color="r", lw=0.4, ls=":")
        a.set_xlim(A[k, 2] - 15, A[k, 2] + 35)
        a.set_ylim(A[k, 1] - 45, A[k, 1] + 5)
        a.set_aspect("equal")
        a.set_title(f"section at {d}°")
        a.set_xlabel("r [mm]")
    axs[0, 0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(f"{OUT}/sections.png", dpi=110)
    plt.close("all")
    sections_1to1(P, A, L, plt)


WHERE = {0: "right", 45: "front-right", 90: "front", 135: "front-left", 180: "left", 225: "back-left",
         270: "back", 315: "back-right"}  # shell azimuth -> robot side (shell frame: 0 = robot's right, 90 = front)


def sections_1to1(P, A, L, plt):
    """The 8 sections at true scale (1 mm on the page = 1 mm on the shell), on one A4 page, for the operator to
    hold against the physical shell (a contour gauge on the lip). Axes from the innermost point: mm outward
    (away from the shell axis) and mm below the crest."""
    from matplotlib.backends.backend_pdf import PdfPages

    MM = 1 / 25.4
    W, H = 45.0, 50.0  # axes size [mm]: outward -10..+35, depth -4..+46
    fig = plt.figure(figsize=(210 * MM, 297 * MM))
    fig.text(0.5, 1 - 10 / 297, "Reachy Mini shell: cuts through the rim of the opening, at true scale "
             "(print at 100 %, not fit to page)", ha="center", fontsize=9)
    fig.text(0.5, 1 - 15 / 297, "From Pollen Robotics' visual mesh body_top_3dprint.stl (CC BY-NC-SA). "
             "In each cut the shell axis is to the left, outside to the right, the crest at the top.",
             ha="center", fontsize=7)
    for i, d in enumerate((0, 45, 90, 135, 180, 225, 270, 315)):
        seg, rr = section(P, d)
        k = int(d / STEP)
        r0, crest = A[k, 2], A[k, 1]
        col, row = i % 3, i // 3
        ax = fig.add_axes([(18 + col * 65) / 210, 1 - (32 + H + row * (H + 30)) / 297, W / 210, H / 297])
        for s, z in zip(rr * 1e3, seg[:, :, 2] * 1e3):
            ax.plot(s - r0, crest - z, "k-", lw=0.6)
        rows = np.hypot(L[int(d), :, 0], L[int(d), :, 1]) - r0
        ax.plot(rows, crest - L[int(d), :, 2], "b.", ms=1.5)
        ax.plot(0, crest - A[k, 3], "ro", ms=2.5)
        ax.set_xlim(-10, 35)
        ax.set_ylim(46, -4)
        ax.set_xticks(np.arange(-10, 36, 10))
        ax.set_xticks(np.arange(-10, 36, 1), minor=True)
        ax.set_yticks(np.arange(0, 46, 10))
        ax.set_yticks(np.arange(-4, 47, 1), minor=True)
        ax.grid(which="major", lw=0.4, color="0.6")
        ax.grid(which="minor", lw=0.15, color="0.85")
        ax.tick_params(labelsize=5)
        ax.set_xlabel("mm outward from the innermost point", fontsize=5)
        ax.set_ylabel("mm below the crest", fontsize=5)
        ax.set_title(f"{d}\u00b0, {WHERE[d]}: crest z {crest:.1f} mm\ninnermost {A[k, 4]:.1f} mm below the crest, "
                     f"{r0:.1f} mm from the axis", fontsize=5.5)
    fig.text(18 / 210, 22 / 297, "Red: the innermost point within 30 mm of the crest. Blue: the rod test's table "
             "(the lip, then the inner wall every mm). Shell azimuth: 0\u00b0 robot's right, 90\u00b0 front.",
             fontsize=6.5)
    fig.text(18 / 210, 17 / 297, "Scale check: the black bar must measure 50 mm.", fontsize=6.5)
    bar = fig.add_axes([18 / 210, 10 / 297, 50 / 210, 2 / 297])
    bar.axis("off")
    bar.add_patch(plt.Rectangle((0, 0), 1, 1, color="k", transform=bar.transAxes))
    with PdfPages(f"{OUT}/sections_1to1.pdf", metadata={"CreationDate": None, "ModDate": None}) as pdf:
        pdf.savefig(fig)
    plt.close(fig)


if __name__ == "__main__":
    main()
