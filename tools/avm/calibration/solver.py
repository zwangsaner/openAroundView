"""Bundle adjustment jobs, hold-out evaluation and rig export."""

import json
import subprocess

import cv2
import numpy as np

from .geometry import ground, initial_pose, optical_pose, project, rays, vector
from .targets import NAMES, PAIRS, detect, observations, tag_map


def worker(executable, payload, *args):
    run = subprocess.run(
        [str(executable.resolve()), *args],
        check=False,
        input=json.dumps(payload, allow_nan=False),
        capture_output=True,
        text=True,
    )
    if run.returncode:
        raise ValueError(run.stderr.strip() or "Calibration worker failed")
    return json.loads(run.stdout) if run.stdout else None


def stats(errors):
    e = np.asarray(errors)
    if not e.size or not np.isfinite(e).all():
        raise ValueError("Missing or nonfinite error measurements")
    return {
        "count": e.size,
        "rms": float(np.sqrt(np.mean(e**2))),
        "median": float(np.median(e)),
        "p95": float(np.percentile(e, 95)),
        "maximum": float(e.max()),
    }


def residuals(camera, points, pose):
    return np.linalg.norm(project(camera, points[:, :3], pose) - points[:, 3:], axis=1)


def angles(camera, pixels):
    directions = rays(camera, pixels)
    return np.rad2deg(np.arccos(np.clip(directions[:, 2], -1.0, 1.0)))


def fit_lens(executable, job, size, sets, model):
    mei = model == "MEI"
    angle = np.deg2rad(job["horizontalFovDeg"]) / 2
    if not 0 < angle < np.pi:
        raise ValueError("Invalid horizontal field of view")
    w, h = size
    f = w / (2 * np.tan(angle / 2) if mei else 2 * angle)
    camera = {
        "model": model,
        "imageSize": size,
        "intrinsics": [f, f, (w - 1) / 2, (h - 1) / 2],
        "distortion": [0.0] * 4,
    }
    if mei:
        camera["xi"] = 1.0
    train = [p for i, p in enumerate(sets) if i % 5]
    hold = [p for i, p in enumerate(sets) if not i % 5]
    poses = np.array([initial_pose(camera, p) for p in train])
    normals = np.array([cv2.Rodrigues(p[:3])[0][:, 2] for p in poses])
    if np.linalg.norm(np.std(normals, axis=0)) < 0.08:
        raise ValueError("Insufficient target tilt diversity")
    views = [{"lens": 0, "pose": i, "board": 0, "points": p.tolist()} for i, p in enumerate(train)]
    result = worker(
        executable,
        {
            "intrinsic": True,
            "imageSize": size,
            "pixelSigma": job["pixelSigma"],
            "boardSigma": [0],
            "lenses": [vector(camera).tolist()],
            "mei": [mei],
            "poses": poses.tolist(),
            "views": views,
        },
    )
    k = result["lenses"][0]
    camera.update(intrinsics=k[:4], distortion=k[4:8])
    if mei:
        camera["xi"] = k[8]
    uv = np.concatenate(train)[:, 3:]
    angle = angles(camera, uv)
    if angle.max() < 45 or np.any(np.ptp(uv, axis=0) < np.array(size) * 0.45):
        raise ValueError("Insufficient field coverage for a fisheye fit")
    fit = stats(np.concatenate([residuals(camera, p, np.array(r)) for p, r in zip(train, result["poses"])]))
    checks = []
    incident = []
    for p in hold:
        # Estimate only this held-out board pose with one diagonal of every tag.
        pose = initial_pose(camera, p[::2])
        checks.extend(residuals(camera, p[1::2], pose))
        incident.extend(angles(camera, p[1::2, 3:]))
    rings = {}
    for lower in range(0, 180, 15):
        mask = (np.asarray(incident) >= lower) & (np.asarray(incident) < lower + 15)
        if mask.any():
            rings[f"{lower}-{lower + 15}"] = stats(np.asarray(checks)[mask])
    return camera, {
        "fitPx": fit,
        "holdoutPx": stats(checks),
        "holdoutPxByIncidentDeg": rings,
        "maxIncidentDeg": float(angle.max()),
        "usedViews": len(train),
        "heldOutViews": len(hold),
    }


def intrinsic(executable, root, name, job, model, max_px):
    size, views, rejected = observations(root / "intrinsics" / name.lower(), [job["intrinsicBoard"]])
    sets = []
    previous = []

    # Avoid leaking essentially the same stationary board into both sets.
    def duplicate(found, old):
        common = sorted(found.keys() & old.keys())
        if len(common) < 4:
            return False
        shifts = np.concatenate([found[k][1][:, 3:] - old[k][1][:, 3:] for k in common])
        return np.median(np.linalg.norm(shifts, axis=1)) < 2.0

    for path, found in views:
        if len(found) < 4 or any(duplicate(found, old) for old in previous):
            rejected.append(path)
        else:
            previous.append(found)
            sets.append(np.concatenate([found[k][1] for k in sorted(found)]))
    if len(sets) < 10:
        raise ValueError(f"{name} needs at least 10 different views with 4+ tags")
    candidates = {}
    failures = {}
    for key in ["EQUIDISTANT", "MEI"] if model == "auto" else [model]:
        try:
            lens, report = fit_lens(executable, job, size, sets, key)
            worst = max(report[m]["p95"] for m in ("fitPx", "holdoutPx"))
            if worst > max_px:
                raise ValueError(f"Training or held-out P95 {worst:.2f} exceeds {max_px} px")
            candidates[key] = lens, report
        except (ValueError, cv2.error) as exc:
            failures[key] = str(exc)
    if not candidates:
        raise ValueError(f"No usable fit for {name}: {failures}")

    def score(key):
        return candidates[key][1]["holdoutPx"]["p95"] + (0.05 if key == "MEI" else 0)

    chosen = min(candidates, key=score)
    return candidates[chosen][0], {
        "selected": chosen,
        "rejected": rejected,
        "failures": failures,
        "models": {k: v[1] for k, v in candidates.items()},
    }


def camera_data(camera):
    model = camera.get("model", "EQUIDISTANT")
    result = {key: camera[key] for key in ("imageSize", "intrinsics", "distortion")}
    result["model"] = model
    if model == "MEI":
        result["xi"] = camera["xi"]
    vector(result)
    return result


def fit_rig(executable, root, job, cameras):
    boards = job["boards"]
    poses, views = [], []
    coverage = {}
    for i, name in enumerate(NAMES):
        camera = cameras[name]
        _, captures, rejected = observations(root / "rig" / name.lower(), boards, camera["imageSize"])
        groups = {}
        for _, found in captures:
            for b, p in found.values():
                groups.setdefault(b, []).append(p)
        if len(groups) < 2:
            raise ValueError(f"{name} needs observations of at least two surveyed boards")
        points = np.concatenate([p for group in groups.values() for p in group])
        coverage[name] = {
            "boards": sorted(groups),
            "rejected": rejected,
            "maxIncidentDeg": float(angles(camera, points[:, 3:]).max()),
        }
        poses.append(initial_pose(camera, points).tolist())
        for b, group in groups.items():
            views.append({"board": b, "pose": i, "lens": i, "points": np.concatenate(group).tolist()})
    for a, b in PAIRS:
        if not set(coverage[a]["boards"]).intersection(coverage[b]["boards"]):
            raise ValueError(f"No shared board for {a}/{b}")
    adjusted = worker(
        executable,
        {
            "intrinsic": False,
            "poses": poses,
            "views": views,
            "pixelSigma": job["pixelSigma"],
            "boardSigma": [b["sigmaXYM"] for b in boards],
            "lenses": [vector(cameras[n]).tolist() for n in NAMES],
            "mei": [cameras[n]["model"] == "MEI" for n in NAMES],
        },
    )
    for i, name in enumerate(NAMES):
        camera = cameras[name]
        pose = np.array(adjusted["poses"][i])
        rot = cv2.Rodrigues(pose[:3])[0].T
        camera.update(worldFromOptical=rot.tolist(), cameraWorld=(-rot @ pose[3:]).tolist())
        optical_pose(camera)
        if rot[:, 2] @ np.array([[1, 0, 0], [0, -1, 0], [-1, 0, 0], [0, 1, 0]])[i] <= 0:
            raise ValueError(f"{name} optical axis points in the wrong direction")
        errors = []
        for view in views:
            if view["lens"] == i:
                p = np.array(view["points"])
                p[:, :2] += adjusted["boardShiftM"][view["board"]]
                errors.extend(residuals(camera, p, pose))
        coverage[name]["fitPx"] = stats(errors)
    return {"cameras": coverage, "boardShiftM": adjusted["boardShiftM"], "iterations": adjusted["iterations"]}


def ground_detector(camera, boards):
    """Recover foreshortened tags on virtual ground views, with no snapping to survey points."""
    pose = optical_pose(camera)
    patches = []
    for board in boards:
        known = tag_map([board])
        xyz = np.concatenate([xyz for _, xyz in known.values()])
        if np.ptp(xyz[:, 2]) > 1e-6 or "centerM" not in board:
            raise ValueError("Check boards need surveyed horizontal positions")
        # Only use the approximate board footprint to crop a generous search window.
        # The measured corner offsets come solely from the resampled camera image.
        scale = 96 / board["tagM"]
        start = xyz.min(axis=0) - [0.25, 0.25, 0]
        width, height = np.ceil((xyz.max(axis=0) - start)[:2] * scale + 0.25 * scale).astype(int)
        if min(width, height) < 1 or max(width, height) > 4096:
            raise ValueError("Invalid check board scale")
        y, x = np.mgrid[0:height, 0:width]
        # X forward, Y left. Screen right is -Y and screen down is -X.
        world = start + np.stack([height - 1 - y, width - 1 - x, np.zeros_like(x)], axis=2) / scale
        try:
            uv = project(camera, world.reshape(-1, 3), pose).reshape(height, width, 2)
        except ValueError:
            continue  # Outside a unified camera's valid field.
        if not ((uv >= 0) & (uv < camera["imageSize"])).all(axis=2).any():
            continue
        patches.append((known, np.float32(uv), start, scale))

    def find(image, _known):
        result = {}
        for known, uv, start, scale in patches:
            patch = cv2.remap(image, uv, None, cv2.INTER_LINEAR)
            h, w = patch.shape
            for tag, pixel in detect(patch, known).items():
                points = (
                    start + np.column_stack([h - 1 - pixel[:, 1], w - 1 - pixel[:, 0], np.zeros(4)]) / scale
                )
                result[tag] = project(camera, points, pose)
        return result

    return find


def verify(root, job, cameras):
    """Check new surveyed ground tags, never the landmarks used by the fit."""
    checks = job["checkBoards"]
    if set(tag_map(checks)).intersection(tag_map(job["boards"])):
        raise ValueError("Check IDs must be independent of calibration boards")
    measured = {}
    report = {"cameras": {}, "seams": {}}
    for name in NAMES:
        camera = cameras[name]
        pose = optical_pose(camera)
        _, captures, rejected = observations(
            root / "check" / name.lower(), checks, camera["imageSize"], ground_detector(camera, checks)
        )
        per_tag = {}
        for _, found in captures:
            for tag, (_, p) in found.items():
                per_tag.setdefault(tag, []).append(p)
        # Repeated stationary images of a corner count as one physical location.
        locations = {}
        diffs = []
        pixels = []
        observations_by_tag = {}
        for tag, frames in per_tag.items():
            p = np.median(frames, axis=0)
            if np.ptp(p[:, 2]) > 1e-6:
                raise ValueError("Check boards must be horizontal")
            locations[tag] = ground(camera, p[:, 3:], p[:, 2])
            offsets = (locations[tag] - p[:, :2]) * 1000
            diffs.extend(np.linalg.norm(offsets, axis=1))
            pixels.extend(residuals(camera, p, pose))
            observations_by_tag[str(tag)] = {
                "captures": len(frames),
                "surveyXYZM": p[:, :3].tolist(),
                "observedPx": p[:, 3:].tolist(),
                "errorXYMm": offsets.tolist(),
            }
        measured[name] = locations
        report["cameras"][name] = {
            "absoluteMm": stats(diffs),
            "reprojectionPx": stats(pixels),
            "tags": observations_by_tag,
            "rejected": rejected,
        }
    for a, b in PAIRS:
        common = measured[a].keys() & measured[b].keys()
        if len(common) < 2:
            raise ValueError(f"Need at least two common independent check tags for {a}/{b}")
        delta = np.concatenate([measured[a][t] - measured[b][t] for t in sorted(common)])
        seam = stats(1000 * np.linalg.norm(delta, axis=1))
        seam["commonTags"] = sorted(common)
        report["seams"][a + "_" + b] = seam
    return report


def solve(executable, root, job, known, model, max_px):
    if not np.isfinite(max_px) or max_px <= 0:
        raise ValueError("Invalid pixel tolerance")
    if any("centerM" not in b for b in job["boards"]):
        raise ValueError("All boards need measured centers")
    cameras = {}
    report = {"intrinsics": {}}
    for name in NAMES:
        if known is None:
            lens, metrics = intrinsic(executable, root, name, job, model, max_px)
            report["intrinsics"][name] = metrics
        else:
            lens = camera_data(known["cameras"][name])
            report["intrinsics"][name] = "supplied"
        cameras[name] = lens
    report["extrinsics"] = fit_rig(executable, root, job, cameras)
    for name, info in report["extrinsics"]["cameras"].items():
        if known is None:
            metrics = report["intrinsics"][name]
            covered = metrics["models"][metrics["selected"]]["maxIncidentDeg"]
            if info["maxIncidentDeg"] > covered + 2:
                raise ValueError(
                    f"{name} rig uses {info['maxIncidentDeg']:.1f} degrees but intrinsic training only "
                    f"covers {covered:.1f}. Capture peripheral target views."
                )
        if info["fitPx"]["p95"] > max_px:
            raise ValueError(f"{name} extrinsic P95 {info['fitPx']['p95']:.2f} exceeds {max_px} px")
    rig = {"cameras": cameras}
    worker(executable, rig, "--check-rig")
    return rig, report
