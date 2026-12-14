"""Export the cockpit bowl and project its ground and upper wall into the calibrated fisheyes."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import zlib

import cv2
import numpy as np

from .bowl_texture import sample_fisheyes, smoothstep, sampling_confidence
from .surface_assets import CAMERA_ORDER, export_bowl, read_frames
from .near_ground import clearance


def aperture_mask(first, second):
    # Retain only fixed black regions attached to the sensor border in both recorded poses.
    dark = ((first.max(axis=2) < 3) & (second.max(axis=2) < 3)).astype(np.uint8)
    _, labels = cv2.connectedComponents(dark)
    edge = np.unique(np.concatenate([labels[0], labels[-1], labels[:, 0], labels[:, -1]]))
    blocked = np.isin(labels, edge[edge != 0]).astype(np.uint8)
    return cv2.dilate(blocked, np.ones((3, 3), np.uint8))


def sampling_map(bowl, cameras, first, masks):
    _, original, density = sample_fisheyes(bowl.atlas, cameras, first, measure_density=True)
    h, w = bowl.atlas.shape[:2]
    rings = len(bowl.vertices)
    ring = np.linspace(0, rings-1, h, dtype=np.float32)[:, None, None]
    outer = smoothstep(bowl.first_wall_ring-6, bowl.first_wall_ring+3, ring)
    maps = np.zeros((4, h, w, 4), dtype="<u2")
    blocked_texels = []
    for i, name in enumerate(cameras):
        uv = bowl.atlas[..., 3+2*i:5+2*i]
        camera = cameras[name]
        if "groundBottom" in camera:
            free = clearance(uv * np.asarray(camera["imageSize"]), camera)
            original[..., i] *= np.clip(free / 24., 0., 1.)
        if masks is not None:
            pixel = uv * np.array(first[name].shape[1::-1], dtype=np.float32)
            blocked = cv2.remap(masks[name], pixel[..., 0].copy(), pixel[..., 1].copy(),
                                cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=1)
            blocked_texels.append(int(((blocked > 0) & (original[..., i] > 0)).sum()))
            original[..., i] *= (blocked == 0)
        density[..., i] *= original[..., i] > 0
        valid = original[..., i] > 0
        # Interpolate UVs independently of unavailable neighbours across validity boundaries.
        maps[i, ..., :2] = np.rint(np.clip(uv, 0, 1) * valid[..., None] * 65535).astype("<u2")
        maps[i, ..., 3] = valid.astype("<u2") * 65535
    confidence = sampling_confidence(original, density, outer)
    maps[..., 2] = np.rint(np.clip(confidence.transpose(2, 0, 1), 0, 1)*65535).astype("<u2")
    return maps, blocked_texels


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("exporter", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--vehicle-config", type=Path, help="Vehicle dimensions and parking guide JSON")
    parser.add_argument("--near-ground", type=Path, help="Append steering-dependent metric maps for this vehicle")
    parser.add_argument("--panorama", action="store_true", help="Use a distant projection for the 3D wall")
    parser.add_argument("--ideal-lens", action="store_true",
                        help="Use calibrated optical support for unobstructed synthetic lenses")
    args = parser.parse_args()
    calibration = args.capture / "calibration.json"
    calibration_bytes = calibration.read_bytes()
    meta = json.loads(calibration_bytes)
    cameras = {name: meta["cameras"][name] for name in CAMERA_ORDER}
    first = masks = None
    if not args.ideal_lens:
        first, second = [read_frames(args.capture / ("position-" + p), cameras) for p in ("A", "B")]
        masks = {name: aperture_mask(first[name], second[name]) for name in cameras}
    with tempfile.TemporaryDirectory() as work:
        for profile in (("panorama", "extended", "raised") if args.panorama else ("extended", "raised")):
            bowl = export_bowl(args.exporter.resolve(), calibration, profile, Path(work), args.vehicle_config)
            maps, blocked_texels = sampling_map(bowl, cameras, first, masks)
            supported = np.any(maps[..., 2] != 0, axis=0)
            h, w = supported.shape
            rings, columns = bowl.vertices.shape[:2]
            wall_row = int(np.ceil(bowl.first_wall_ring * (h - 1) / (rings - 1)))
            if profile == "raised" or supported[wall_row:].all():
                break
            print(f"The {profile} wall exceeds calibrated camera coverage. Trying the next surface.")

    xyz = np.concatenate([bowl.vertices[..., :3], bowl.vertices[:, :1, :3]], axis=1)
    u, v = np.meshgrid(np.linspace(0, 1, columns+1), np.linspace(0, 1, rings))
    vertices = np.dstack([xyz, u, v]).astype("<f4")
    faces = bowl.indices.astype(np.int32)
    col = faces % columns
    seam = (np.ptp(col, axis=1) > columns//2)[:, None]
    indices = (faces//columns * (columns+1) + col + columns*((col == 0) & seam)).astype("<u4")
    data = b"OSVBOWL2" + struct.pack("<6I2f", w, h, vertices.size//5, indices.size, rings, columns,
                                     (bowl.first_wall_ring-6)/(rings-1), (bowl.first_wall_ring+3)/(rings-1))
    data += hashlib.sha256(calibration_bytes).digest() + vertices.tobytes() + indices.tobytes() + maps.tobytes()
    if args.near_ground:
        extra = args.near_ground.read_bytes()
        if len(extra) < 84 or extra[52:84] != hashlib.sha256(calibration_bytes).digest():
            raise ValueError("Near-ground map and sensor calibration differ")
        data = b"OSVBOWL3" + data[8:] + extra
    args.output.write_bytes(struct.pack(">I", len(data)) + zlib.compress(data, 7))
    print(f"{profile} surface {w} x {h}, {indices.size//3} triangles, blocked rim/body samples {blocked_texels}, "
          f"supported atlas {supported.mean():.6f}")


if __name__ == "__main__":
    main()
