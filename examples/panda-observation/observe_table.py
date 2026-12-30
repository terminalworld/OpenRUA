"""Check all configured cameras and measure the simulated table view."""

import argparse
from datetime import datetime, timezone
from pathlib import Path
import subprocess
import sys


def center_depth(depth):
    """Return the closest valid pixel to the center within a 5-pixel radius."""
    import numpy as np

    if depth.dtype != np.float32 or depth.ndim != 2:
        raise ValueError("Expected this simulator's metric 32FC1 depth array")
    h, w = depth.shape
    y, x = np.ogrid[:h, :w]
    distance = (x - w // 2) ** 2 + (y - h // 2) ** 2
    valid = np.isfinite(depth) & (depth > 0) & (distance <= 25)
    if not valid.any():
        raise ValueError("No finite positive depth within 5 pixels of the center")
    row, col = np.unravel_index(np.where(valid, distance, 26).argmin(), depth.shape)
    return col, row, depth[row, col]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="agentview", help="camera name in machine.yaml")
    parser.add_argument("--machine", type=Path, help="camera manifest to pass to both tools")
    args = parser.parse_args()
    import numpy as np

    out = Path("observations") / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    out.mkdir(parents=True)
    tools = Path("tools/perception")
    manifest = ["--machine", args.machine] if args.machine else []
    check = subprocess.run([sys.executable, tools / "check_cameras.py", *manifest])
    snap = [sys.executable, tools / "cam_snap.py", *manifest, args.camera]
    color = subprocess.run([*snap, out / "color.png"])
    depth = subprocess.run([*snap, out / "depth.png", "--depth"])
    if not depth.returncode:
        x, y, z = center_depth(np.load(out / "depth.npy"))
        result = f"{args.camera} (x={x}, y={y}) depth = {z:.6f} m"
        (out / "measurement.txt").write_text(result + "\n")
        print(result)
    return check.returncode or color.returncode or depth.returncode


if __name__ == "__main__":
    raise SystemExit(main())
