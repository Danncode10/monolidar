#!/usr/bin/env python3
"""Render a monolidar .ply point cloud to a PNG from a few viewpoints (needs numpy + matplotlib).

    python3 scripts/view_cloud.py out/cloud.ply -o out/cloud.png
"""

from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def read_ply(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """Reads monolidar's ASCII PLY: returns (N,3) xyz and (N,3) rgb in 0..1."""
    with path.open() as f:
        count = 0
        for line in f:
            if line.startswith("element vertex"):
                count = int(line.split()[-1])
            if line.strip() == "end_header":
                break
        data = np.loadtxt(f, max_rows=count, ndmin=2)
    if data.size == 0:
        raise SystemExit(f"{path} has no points")
    return data[:, :3], data[:, 3:6] / 255.0


def drop_outliers(xyz: np.ndarray, rgb: np.ndarray, pct: float = 2.0):
    """Keeps points inside the pct..100-pct percentile box, so stray far points don't
    shrink the scene to a dot."""
    lo = np.percentile(xyz, pct, axis=0)
    hi = np.percentile(xyz, 100 - pct, axis=0)
    keep = np.all((xyz >= lo) & (xyz <= hi), axis=1)
    return xyz[keep], rgb[keep]


def render(xyz: np.ndarray, rgb: np.ndarray, out: Path, max_points: int) -> None:
    xyz, rgb = drop_outliers(xyz, rgb)
    if len(xyz) > max_points:
        keep = np.random.default_rng(0).choice(len(xyz), max_points, replace=False)
        xyz, rgb = xyz[keep], rgb[keep]
    views = [("front", 5, -90), ("three-quarter", 25, -60), ("top-down", 89, -90)]
    fig = plt.figure(figsize=(15, 5), facecolor="#0b0b10")
    for i, (name, elev, azim) in enumerate(views, start=1):
        ax = fig.add_subplot(1, 3, i, projection="3d", facecolor="#0b0b10")
        # Plot as (x, z, y) so "forward" is depth into the scene and up is up.
        ax.scatter(xyz[:, 0], xyz[:, 2], xyz[:, 1], c=rgb, s=1.2, linewidths=0)
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(name, color="white")
        ax.set_axis_off()
        ax.set_box_aspect((np.ptp(xyz[:, 0]), np.ptp(xyz[:, 2]), np.ptp(xyz[:, 1])))
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=110, facecolor=fig.get_facecolor())
    print(f"saved {out}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("ply", type=Path)
    parser.add_argument("-o", "--output", type=Path, default=Path("out/cloud.png"))
    parser.add_argument("--max-points", type=int, default=60_000)
    args = parser.parse_args()
    xyz, rgb = read_ply(args.ply)
    render(xyz, rgb, args.output, args.max_points)


if __name__ == "__main__":
    main()
