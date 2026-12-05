#!/usr/bin/env python3
"""Plot monolidar scan CSVs (from --scan-csv): a polar view of one frame and a range-over-time
heatmap of the whole video. Needs numpy + matplotlib.

    python3 scripts/plot_scans.py out/scans.csv -o out/scans.png --frame 0
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def load(path: Path) -> dict[int, np.ndarray]:
    """Returns {frame: array of (azimuth_deg, range, hit)} in beam order."""
    frames: dict[int, list[tuple[float, float, int]]] = {}
    with path.open(newline="") as f:
        for row in csv.DictReader(f):
            frames.setdefault(int(row["frame"]), []).append(
                (float(row["azimuth_deg"]), float(row["range"]), int(row["hit"]))
            )
    if not frames:
        raise SystemExit(f"{path} has no scans")
    return {k: np.array(v) for k, v in sorted(frames.items())}


def plot(frames: dict[int, np.ndarray], frame: int, out: Path) -> None:
    if frame not in frames:
        raise SystemExit(f"frame {frame} not in file (have {min(frames)}..{max(frames)})")
    scan = frames[frame]
    hits = scan[scan[:, 2] == 1]

    fig = plt.figure(figsize=(13, 5), facecolor="#0b0b10")
    polar = fig.add_subplot(1, 2, 1, projection="polar", facecolor="#0b0b10")
    polar.set_theta_zero_location("N")
    polar.set_theta_direction(-1)  # positive azimuth = right, as in the image
    polar.scatter(np.radians(hits[:, 0]), hits[:, 1], c=-hits[:, 1], cmap="inferno", s=10)
    polar.set_thetamin(scan[:, 0].min())
    polar.set_thetamax(scan[:, 0].max())
    polar.set_title(f"scan, frame {frame}", color="white")
    polar.tick_params(colors="#888")

    heat = fig.add_subplot(1, 2, 2, facecolor="#0b0b10")
    grid = np.array([np.where(s[:, 2] == 1, s[:, 1], np.nan) for s in frames.values()])
    im = heat.imshow(grid, aspect="auto", cmap="inferno_r", interpolation="nearest")
    heat.set_xlabel("beam (left to right)", color="#ccc")
    heat.set_ylabel("frame", color="#ccc")
    heat.set_title("range over time (dark = far / no return)", color="white")
    heat.tick_params(colors="#888")
    fig.colorbar(im, ax=heat, label="relative range")

    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=110, facecolor=fig.get_facecolor())
    print(f"saved {out}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv", type=Path)
    parser.add_argument("-o", "--output", type=Path, default=Path("out/scans.png"))
    parser.add_argument("--frame", type=int, default=0)
    args = parser.parse_args()
    plot(load(args.csv), args.frame, args.output)


if __name__ == "__main__":
    main()
