from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Bowl:
    indices: np.ndarray
    vertices: np.ndarray
    atlas: np.ndarray
    first_wall_ring: int

    @classmethod
    def read(cls, path):
        with open(path, "rb") as stream:
            rings, columns, wall, count, rows, width = map(int, np.fromfile(stream, dtype="<u4", count=6))
            if not 0 < wall < rings or min(columns, rows, width) < 2 or count % 3:
                raise ValueError(f"Invalid bowl header in {path}")
            indices = np.fromfile(stream, dtype="<u4", count=count).reshape(-1, 3)
            vertices = np.fromfile(stream, dtype="<f4", count=rings * columns * 11).reshape(rings, columns, 11)
            atlas = np.fromfile(stream, dtype="<f4").reshape(rows, width, 11)
        if len(indices) == 0 or indices.max() >= rings * columns:
            raise ValueError(f"Invalid triangle indices in {path}")
        return cls(indices, vertices, atlas, wall)


def smoothstep(low, high, values):
    t = np.clip((values - low) / (high - low), 0, 1)
    return t * t * (3 - 2 * t)


def angular_derivative(array):
    # The ring is periodic even where the texture atlas wraps.
    return 0.5 * (np.roll(array, -1, axis=1) - np.roll(array, 1, axis=1))


def projection_density(points, pixels):
    """Smallest singular value of the projection Jacobian, in source pixels per metre."""
    along_ring = angular_derivative(points)
    along_radius = np.gradient(points, axis=0)
    length = np.maximum(np.linalg.norm(along_ring, axis=-1), 1e-5)
    tangent = along_ring / length[..., None]
    parallel = (along_radius * tangent).sum(axis=-1)
    radial_length = np.linalg.norm(along_radius - tangent * parallel[..., None], axis=-1)
    j_ring = angular_derivative(pixels) / length[..., None]
    j_radial = (np.gradient(pixels, axis=0) - j_ring * parallel[..., None])
    j_radial /= np.maximum(radial_length, 1e-5)[..., None]

    det = j_ring[..., 0] * j_radial[..., 1] - j_ring[..., 1] * j_radial[..., 0]
    energy = (j_ring * j_ring + j_radial * j_radial).sum(axis=-1)
    discriminant = np.maximum(energy * energy - 4 * det * det, 0)
    largest = np.sqrt(0.5 * (energy + np.sqrt(discriminant)))
    return np.abs(det) / np.maximum(largest, 1e-6)


def sample_fisheyes(grid, cameras, frames, measure_density=False):
    points = grid[..., :3].copy()
    colors, weights, densities = [], [], []
    for index, (name, camera) in enumerate(cameras.items()):
        width, height = camera["imageSize"] if frames is None else frames[name].shape[1::-1]
        pixel = grid[..., 3 + 2 * index:5 + 2 * index] * np.array([width, height], dtype=np.float32)
        x, y = pixel.transpose(2, 0, 1)
        margin = np.minimum.reduce((x, width - 1 - x, y, height - 1 - y))
        ray = points - np.asarray(camera["cameraWorld"], dtype=np.float32)
        forward = np.asarray(camera["worldFromOptical"], dtype=np.float32)[:, 2]
        facing = np.maximum(ray @ forward / np.maximum(np.linalg.norm(ray, axis=-1), 1e-6), 0)
        feather = 20.0 * width / camera["imageSize"][0]
        weight = facing ** 3 * np.clip(margin / feather, 0, 1)
        if frames is not None:
            colors.append(cv2.remap(frames[name], x.copy(), y.copy(), cv2.INTER_LINEAR).astype(np.float32) / 255)
        weights.append(weight)

        if measure_density:
            # A sentinel UV beyond the image must not create an apparent high-density derivative.
            valid = np.any(pixel != 0, axis=-1)
            adjacent = valid & np.roll(valid, 1, axis=1) & np.roll(valid, -1, axis=1)
            adjacent[1:] &= valid[:-1]
            adjacent[:-1] &= valid[1:]
            density = projection_density(points, pixel)
            densities.append(np.where(adjacent, density, 0))
    samples = np.stack(colors, axis=2) if colors else None
    density = np.stack(densities, axis=2) if measure_density else None
    return samples, np.stack(weights, axis=2), density


def normalize(weights):
    total = weights.sum(axis=-1, keepdims=True)
    return np.divide(weights, total, out=np.zeros_like(weights), where=total > 1e-8)


def mix(samples, weights):
    color = (samples * weights[..., None]).sum(axis=2)
    color[weights.sum(axis=2) == 0] = (0.35, 0.38, 0.43)
    return color


def vertex_color_baseline(bowl, cameras, frames):
    samples, weights, _ = sample_fisheyes(bowl.vertices, cameras, frames)
    return np.power(mix(samples, normalize(weights)), 2.2).reshape(-1, 3)


def sampling_confidence(original, density, outer):
    density_ratio = density / np.maximum(density.max(axis=2, keepdims=True), 1e-6)
    return original * (1 - 0.7 * outer * (1 - density_ratio))


def texture_maps(bowl, cameras, frames, optimized):
    samples, original, density = sample_fisheyes(bowl.atlas, cameras, frames, measure_density=True)
    fraction = np.linspace(0, len(bowl.vertices) - 1, len(bowl.atlas), dtype=np.float32)[:, None, None]
    outer = smoothstep(bowl.first_wall_ring - 6, bowl.first_wall_ring + 3, fraction)
    # At least two useful sources must see the texel for it to contribute to the overlap metric.
    raw = normalize(original)
    dominant = np.argmax(raw, axis=2)[..., None, None]
    reference = np.take_along_axis(samples, dominant, axis=2)
    difference = np.mean(np.abs(samples - reference), axis=-1) * 255
    disagrees = np.any((raw > 0.08) & (difference > 18), axis=2) & (outer[..., 0] > 0.6)

    if optimized:
        # Keep the incidence/edge feather on the road and favor denser projections on the wall.
        confidence = sampling_confidence(original, density, outer)
        dominant = np.argmax(confidence, axis=2)[..., None, None]
        reference = np.take_along_axis(samples, dominant, axis=2)
        difference = np.mean(np.abs(samples - reference), axis=-1) * 255
        # Match the GPU seam feather before sharpening the wall weights.
        best = confidence.max(axis=2, keepdims=True)
        lead = (best - confidence) / np.maximum(best, 1e-5)
        confidence = np.power(confidence, 1 + 0.9 * outer)
        confidence *= 1 - 0.985 * outer * smoothstep(0, .14, lead) * smoothstep(8, 30, difference)
        weights = normalize(confidence)
    else:
        weights = raw

    support = weights.sum(axis=2) > 0
    transition = ((fraction[..., 0] > bowl.first_wall_ring) &
                  (fraction[..., 0] <= bowl.first_wall_ring + 6) & support)
    upper_wall = (fraction[..., 0] > bowl.first_wall_ring + 6) & support
    return mix(samples, weights), {
        "disagrees": disagrees,
        "secondary": 1 - weights.max(axis=2),
        "density": (weights * density).sum(axis=2),
        "support": support,
        "transition": transition,
        "upper_wall": upper_wall,
    }


def compare_maps(before, after):
    common_overlap = before["disagrees"] & after["disagrees"]
    metrics = {"disagreeingOverlapTexels": int(common_overlap.sum())}
    for key, stats in (("before", before), ("after", after)):
        metrics[key] = {
            "coverage": float(stats["support"].mean()),
            "secondaryWeight": float(stats["secondary"][common_overlap].mean()) if common_overlap.any() else None,
            "transitionDensityP10": float(np.percentile(stats["density"][stats["transition"]], 10)),
            "transitionDensityMedian": float(np.median(stats["density"][stats["transition"]])),
            "upperWallDensityMedian": float(np.median(stats["density"][stats["upper_wall"]])),
        }
    return metrics


def encode_atlas(color):
    # Match the existing emissive vertex bake, whose input is converted to linear with gamma 2.2.
    linear = np.power(np.clip(color, 0, 1), 2.2)
    encoded = np.where(linear <= 0.0031308, 12.92 * linear, 1.055 * linear ** (1 / 2.4) - 0.055)
    return np.round(encoded * 255).astype(np.uint8)
