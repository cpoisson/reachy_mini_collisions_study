"""Plot original / per-tick filter / optimised for one move (from experiments/07_trajectory_optimisation/results/optimisation_<move>.npz).

    uv run --no-project --with matplotlib --with numpy python experiments/07_trajectory_optimisation/plot_optimisation.py dying1

Head axes in the body frame and body yaw over time (targets solid, predicted measured dotted), then the
clearance (rim60) of the targets and of the predicted measured poses.
"""
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
move = sys.argv[1] if len(sys.argv) > 1 else "dying1"
d = np.load(ROOT / f"experiments/07_trajectory_optimisation/results/optimisation_{move}.npz")
meta = json.loads((ROOT / f"experiments/07_trajectory_optimisation/results/optimisation_{move}.json").read_text())
g, margin = meta["geometry"], meta["margin_mm"]
t = d["t"]
runs = [("original", "0.35"), ("per-tick filter", "tab:orange"), ("optimised", "tab:blue")]
labels = ["x (mm)", "y (mm)", "z (mm)", "roll (°)", "pitch (°)", "head yaw rel. body (°)"]
scale = [1e3] * 3 + [180 / np.pi] * 3
fig, axs = plt.subplots(4, 2, figsize=(13, 12), sharex=True)
for k in range(6):
    ax = axs.flat[k]
    for name, col in runs:
        ax.plot(t, d[f"{name}_axes"][:, k] * scale[k], color=col, lw=1.4, label=f"{name} (target)")
        ax.plot(t, d[f"{name}_pred_axes"][:, k] * scale[k], color=col, lw=1, ls=":", label=f"{name} (predicted measured)")
    ax.set_ylabel(labels[k])
    ax.grid(alpha=0.3)
ax = axs.flat[6]
for name, col in runs:
    ax.plot(t, np.degrees(d[f"{name}_body_yaw"]), color=col, lw=1.4)
    ax.plot(t, np.degrees(d[f"{name}_pred_body_yaw"]), color=col, lw=1, ls=":")
ax.set_ylabel("body yaw (°)")
ax.grid(alpha=0.3)
ax = axs.flat[7]
for name, col in runs:
    ax.plot(t, d[f"{name}_target_{g}"], color=col, lw=1.4)
    ax.plot(t, d[f"{name}_pred_{g}"], color=col, lw=1, ls=":")
ax.axhline(margin, color="red", lw=0.8, ls="--", label=f"margin {margin:g} mm")
ax.set_ylim(-45, 30)
ax.set_ylabel(f"clearance {g} (mm)")
ax.grid(alpha=0.3)
ax.legend(loc="lower right", fontsize=8)
for ax in axs[-1]:
    ax.set_xlabel("time (s)")
axs.flat[0].legend(fontsize=7, ncol=2, loc="best")
tab = meta["table"]
fig.suptitle(f"{move}: original vs per-tick filter (pollen-coarse 8 mm) vs offline optimisation ({g} {margin:g} mm on "
             f"predicted measured poses)\nmin predicted clearance {g}: "
             + ", ".join(f"{k} {v['min_predicted_mm'][g]:.1f} mm" for k, v in tab.items())
             + "; velocity correlation: " + ", ".join(f"{k} {v['vel_corr_mean']:.2f}" for k, v in tab.items()), fontsize=10)
fig.tight_layout()
out = ROOT / f"experiments/07_trajectory_optimisation/results/optimisation_{move}.png"
fig.savefig(out, dpi=110)
print(f"wrote {out.relative_to(ROOT)}")
