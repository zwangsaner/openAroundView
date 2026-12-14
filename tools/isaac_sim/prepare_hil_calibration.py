"""Adapt a simulated fisheye rig to the HIL raster without cropping its field of view."""

import argparse
import json
from pathlib import Path

from scenes.replay import read_scene_asset


def resize_intrinsics(camera, width, height):
    """Map pixel centres independently on both axes, preserving the original optical rays."""
    w, h = camera["imageSize"]
    sx, sy = width / w, height / h
    fx, fy, cx, cy = camera["intrinsics"]
    return {**camera, "imageSize": [width, height],
            "intrinsics": [fx * sx, fy * sy, (cx + .5) * sx - .5, (cy + .5) * sy - .5]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("output", type=Path, help="New calibration.json for the simulated cameras")
    parser.add_argument("--width", type=int, default=1920)
    parser.add_argument("--height", type=int, default=1080)
    args = parser.parse_args()
    if any(n % 2 or n < 128 or n > 4096 for n in (args.width, args.height)):
        parser.error("NV12 raster dimensions must be even and in [128, 4096]")
    rig = json.loads(read_scene_asset(args.scene, "calibration.json"))
    rig["cameras"] = {name: resize_intrinsics(rig["cameras"][name], args.width, args.height)
                      for name in ("FRONT", "RIGHT", "BACK", "LEFT")}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(rig, stream, indent=2, ensure_ascii=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
