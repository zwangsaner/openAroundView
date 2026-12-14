"""Offline sensor visibility and metric near-field maps for the vehicle renderer."""

import hashlib
import struct

import cv2
import numpy as np

from .surface_assets import CAMERA_ORDER


def project(points, camera):
    """Same optical axes and pixel centres as EquidistantCamera::ProjectRay."""
    if camera.get("model", "EQUIDISTANT") != "EQUIDISTANT":
        raise ValueError("Near-ground export expects equidistant cameras")
    ray = (points - np.asarray(camera["cameraWorld"])) @ np.asarray(camera["worldFromOptical"])
    radial = np.linalg.norm(ray[..., :2], axis=-1)
    angle = np.arctan2(radial, ray[..., 2])
    a, b, c, d = camera["distortion"]
    t = angle ** 2
    scale = 1 + t * (a + t * (b + t * (c + t * d)))
    slope = 1 + t * (3*a + t * (5*b + t * (7*c + t * 9*d)))
    fx, fy, cx, cy = camera["intrinsics"]
    uv = ray[..., :2] * (angle * scale / np.maximum(radial, 1e-10))[..., None] * (fx, fy) + (cx, cy)
    cosine = ray[..., 2] / np.maximum(np.linalg.norm(ray, axis=-1), 1e-10)
    return uv, np.where((scale > 0) & (slope > 0), cosine, 0.)


def road_limits(camera, meshes, bin_width=4):
    """Top edge of the opaque lower vehicle, conservatively covering the bilinear footprint.

    These outward-facing lenses see the body along the bottom of the image.
    Project triangle edges, including intermediate columns between vertices.
    This mask is for ground reconstruction only, never for the raw camera view.
    """
    w, h = camera["imageSize"]
    if w % bin_width:
        raise ValueError("Visibility bins must cover the full sensor")
    mask = np.zeros((h, w), np.uint8)
    for points, triangles in meshes:
        uv, cosine = project(points, camera)
        # Rear-hemisphere triangles crossing the projection antipode must not
        # draw a chord across the sensor. Ground blending only uses positive incidence.
        faces = triangles[(cosine[triangles].max(axis=1) > 0) & (cosine[triangles].min(axis=1) > -.5)]
        if not len(faces):
            continue
        pixels = np.rint(uv[faces]).astype(np.int32)
        keep = (pixels.max(axis=1) >= 0).all(axis=1) & (pixels.min(axis=1) < (w, h)).all(axis=1)
        if keep.any():
            cv2.polylines(mask, list(pixels[keep]), True, 255, 1)
    mask = cv2.dilate(mask, np.ones((7, 7), np.uint8))
    top = np.where(mask.any(axis=0), mask.argmax(axis=0), h)
    return (top.reshape(-1, bin_width).min(axis=1) / h).round(7).tolist()


def clearance(uv, camera):
    w, h = camera["imageSize"]
    limits = np.asarray(camera["groundBottom"])
    bins = np.clip(((uv[..., 0] + .5) * len(limits) / w).astype(int), 0, len(limits)-1)
    return limits[bins] * h - (uv[..., 1] + .5)


def near_ground_asset(cameras, length, width, angle_limits, max_degrees, model, calibration, margin=.65, density=120):
    """A static UV layer per sensor and a normalized RGBA weight volume indexed by steering."""
    nx = round((length + 2 * margin) * density)
    ny = round((width + 2 * margin) * density)
    x, y = np.meshgrid(((np.arange(nx)+.5)/nx-.5) * (length + 2*margin),
                       ((np.arange(ny)+.5)/ny-.5) * (width + 2*margin), indexing="ij")
    points = np.stack((x, y, np.zeros_like(x)), axis=-1)
    maps = np.zeros((4, nx, ny, 2), dtype="<u2")
    scores = np.zeros((len(angle_limits), nx, ny, 4), dtype=np.float32)
    for i, name in enumerate(CAMERA_ORDER):
        cam = cameras[name]
        uv, cosine = project(points, cam)
        dims = np.asarray(cam["imageSize"])
        maps[i] = np.rint(np.clip(uv / dims, 0, 1) * 65535)
        border = np.minimum(uv, dims - 1 - uv).min(axis=-1)
        # Use only sensors with positive incidence and fade out before hitting
        # the car. Store UVs independently so interpolation cannot pull them to zero.
        incidence = np.maximum(cosine, 0.) ** 3
        for j, limits in enumerate(angle_limits):
            free = np.minimum(border, clearance(uv, dict(cam, groundBottom=limits[name])))
            scores[j, ..., i] = incidence * np.clip(free / 24., 0., 1.)
    total = scores.sum(axis=-1, keepdims=True)
    weights = np.rint(scores / np.maximum(total, .0001) * 255).astype(np.uint8)
    exterior = (np.abs(x) > length / 2) | (np.abs(y) > width / 2)
    holes = np.count_nonzero(~weights[len(weights)//2].any(axis=-1) & exterior)
    if holes:
        raise ValueError(f"Unobserved road outside the straight vehicle envelope: {holes} cells")
    header = struct.pack("<3I2f", ny, nx, len(weights), margin, np.deg2rad(max_degrees))
    return (header + hashlib.sha256(model).digest() + hashlib.sha256(calibration).digest()
            + maps.tobytes() + weights.tobytes())
