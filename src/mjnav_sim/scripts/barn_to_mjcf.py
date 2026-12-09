#!/usr/bin/env python3
"""Convert an ICRA BARN 30x30 .npy grid into a MuJoCo MJCF world file."""

import argparse
from pathlib import Path
import numpy as np


def convert_barn_npy_to_mjcf(
    npy_path: Path,
    out_xml_path: Path,
    cell_size: float = 0.15,
    origin_x: float = -2.25,
    origin_y: float = 0.0,
    obs_height: float = 0.5,
    robot_include: str = "ddr_robot.xml",
) -> int:
    grid = np.load(npy_path)
    if grid.ndim != 2:
        raise ValueError(f"Expected 2D BARN grid, got shape {grid.shape}")

    rows, cols = grid.shape
    radius = 0.5 * cell_size
    half_h = 0.5 * obs_height

    lines = [
        f'<mujoco model="barn_{npy_path.stem}">',
        f'  <include file="{robot_include}"/>',
        "  <worldbody>",
    ]
    obs_count = 0
    for r in range(rows):
        for c in range(cols):
            if grid[r, c] > 0.5:
                wx = origin_x + (c + 0.5) * cell_size
                wy = origin_y + (r + 0.5) * cell_size
                lines.append(
                    f'    <geom name="obs_{obs_count}" type="cylinder" '
                    f'pos="{wx:.4f} {wy:.4f} {half_h:.4f}" '
                    f'size="{radius:.4f} {half_h:.4f}" '
                    f'rgba="0.72 0.26 0.22 1"/>'
                )
                obs_count += 1
    lines.extend(["  </worldbody>", "</mujoco>"])
    out_xml_path.parent.mkdir(parents=True, exist_ok=True)
    out_xml_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return obs_count


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert BARN .npy grid to MuJoCo MJCF")
    parser.add_argument("npy_path", type=Path)
    parser.add_argument("out_xml", type=Path)
    parser.add_argument("--cell-size", type=float, default=0.15)
    parser.add_argument("--origin-x", type=float, default=-2.25)
    parser.add_argument("--origin-y", type=float, default=0.0)
    args = parser.parse_args()
    n = convert_barn_npy_to_mjcf(args.npy_path, args.out_xml, args.cell_size, args.origin_x, args.origin_y)
    print(f"[barn_to_mjcf] Wrote {n} obstacles -> {args.out_xml}")


if __name__ == "__main__":
    main()
