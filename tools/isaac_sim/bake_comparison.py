"""Prepare comparable bowl textures from two or more Isaac Sim capture positions."""

import argparse
import json
from pathlib import Path
import sys
import tempfile

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from avm.bowl_texture import compare_maps, encode_atlas, texture_maps, vertex_color_baseline
from avm.surface_assets import CAMERA_ORDER, export_bowl, read_frames


def check_meshes(before, after):
    flat = before.first_wall_ring + 1
    if (not np.array_equal(before.indices, after.indices)
            or not np.array_equal(before.vertices[..., :2], after.vertices[..., :2])
            or not np.array_equal(before.vertices[:flat], after.vertices[:flat])
            or not np.array_equal(before.vertices[-1], after.vertices[-1])):
        raise ValueError("The two profiles must share floor, footprint, rim, and triangle indices")
    pts = after.vertices[..., :3].reshape(-1, 3)
    a, b, c = pts[after.indices].transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    regular = np.linalg.norm(normals, axis=1) > 1e-10
    if np.any(normals[regular, 2] <= 0):
        raise ValueError("The bowl contains a reversed triangle")
    for grid in (before.atlas, after.atlas):
        uv = grid[..., 3:]
        if not np.isfinite(uv).all() or np.any((uv < 0) | (uv > 1)):
            raise ValueError("The texture atlas contains invalid camera UVs")
    return {
        "vertices": len(pts), "triangles": len(after.indices),
        "nondegenerateCcwTriangles": int(regular.sum()),
        "maxTransitionLiftM": float((after.vertices[..., 2] - before.vertices[..., 2]).max()),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture_root", type=Path)
    parser.add_argument("exporter", type=Path)
    args = parser.parse_args()
    calibration = args.capture_root / "calibration.json"
    raw = json.loads(calibration.read_bytes())
    cameras = {name: raw["cameras"][name] for name in CAMERA_ORDER}
    captures = sorted(args.capture_root.glob("position-*"))
    if not captures:
        raise ValueError(f"No capture positions in {args.capture_root}")
    with tempfile.TemporaryDirectory(prefix="osv-bake-") as temporary:
        before = export_bowl(args.exporter.resolve(), calibration, "quadratic", Path(temporary))
        after = export_bowl(args.exporter.resolve(), calibration, "raised", Path(temporary))

    metrics = check_meshes(before, after)
    for capture in captures:
        frames = read_frames(capture, cameras)
        baseline = vertex_color_baseline(before, cameras, frames)
        _, before_maps = texture_maps(before, cameras, frames, optimized=False)
        rgb, after_maps = texture_maps(after, cameras, frames, optimized=True)
        (capture / "texture-metrics.json").write_text(json.dumps({
            "mesh": metrics,
            "sourceSize": list(next(iter(frames.values())).shape[1::-1]),
            "atlasSize": list(rgb.shape[1::-1]),
            **compare_maps(before_maps, after_maps),
        }, indent=2) + "\n")
        Image.fromarray(encode_atlas(rgb)).save(capture / "bowl-atlas.png")
        np.savez_compressed(
            capture / "bowl-render.npz",
            baseline=before.vertices[..., :3],
            optimized=after.vertices[..., :3],
            indices=after.indices,
            baseline_color=baseline,
        )
        print(f"Baked {capture.name}")


if __name__ == "__main__":
    main()
