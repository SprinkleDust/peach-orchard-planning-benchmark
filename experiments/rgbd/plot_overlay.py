"""Plot the three evo trajectories in a common horizontal plane in millimeters."""
import argparse
import io
from pathlib import Path
from zipfile import ZipFile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("directory", type=Path, help="Directory with TUM files and evo archives")
args = parser.parse_args()
here = args.directory


def align(name):
    with ZipFile(here / f"{name}-ape.zip") as archive:
        transform = np.load(io.BytesIO(archive.read("alignment_transformation_sim3.npy")))
        ape = np.load(io.BytesIO(archive.read("error_array.npy")))
    assert np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3))
    points = np.loadtxt(here / f"{name}.tum")[:, 1:4]
    return points @ transform[:3, :3].T + transform[:3, 3], transform, ape


ref = np.loadtxt(here / "RGB-D-reference.tum")[:, 1:4]
lego, _, lego_ape = align("LeGO-LOAM")
fast, fast_to_rgbd, fast_ape = align("FAST-LIO")
for points, ape in [(lego, lego_ape), (fast, fast_ape)]:
    assert np.allclose(np.linalg.norm(points - ref, axis=1), ape)

fig, ax = plt.subplots(figsize=(6.8, 3.6), layout="constrained")
for points, name, color, line, marker, step in [
    (ref, "Camera-only RGB-D reference", "#303030", "--", None, 1),
    (lego, "LeGO-LOAM", "#c35423", "-", "o", (1, 12)),
    (fast, "FAST-LIO", "#176197", "-.", "s", (7, 12)),
]:
    # A single rotation of all aligned points makes map XY horizontal.
    xy = 1000 * (points - ref[0]) @ fast_to_rgbd[:3, :3]
    ax.plot(xy[:, 0], xy[:, 1], label=name, color=color, linestyle=line,
            marker=marker, markevery=step, markersize=3.5,
            markerfacecolor="white", linewidth=1.5)
ax.set(xlabel="X (mm)", ylabel="Y (mm)")
ax.grid(alpha=0.22)
ax.legend(loc="best", frameon=True)
for suffix in ("pdf", "png"):
    fig.savefig(here / f"Three-trajectories-RGBD-mm.{suffix}", dpi=300)
