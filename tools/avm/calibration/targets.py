"""Metric AprilTag 36h11 boards. Tag corners are TL, TR, BR, BL in print order."""

import json
from pathlib import Path

import cv2
import numpy as np

NAMES = ("FRONT", "RIGHT", "BACK", "LEFT")
PAIRS = tuple(zip(NAMES, NAMES[1:] + NAMES[:1]))


def dictionary():
    if not hasattr(cv2, "aruco"):
        raise ValueError("Install opencv-contrib-python with aruco support")
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)


def layout(half_size):
    def board(index, direction, distance, tilt):
        x, y = direction
        center = (np.array(half_size) + distance) * direction
        return {
            "firstId": 4 * index,
            "grid": [2, 2],
            "tagM": 0.4,
            "gapM": 0.12,
            "marginM": 0.05,
            "centerM": [*center, 0.51 * np.sin(np.deg2rad(tilt))],
            "yawDeg": float(np.rad2deg(np.arctan2(y, x))),
            "tiltDeg": tilt,
            "sigmaXYM": 0.005,
        }

    corners = [(1, -1), (-1, -1), (-1, 1), (1, 1)]
    ends = [(1, 0), (0, -1), (-1, 0), (0, 1)]
    return {
        "pixelSigma": 0.5,
        "horizontalFovDeg": 180,
        "intrinsicBoard": {"firstId": 100, "grid": [6, 5], "tagM": 0.08, "gapM": 0.024, "marginM": 0.02},
        "boards": [board(i, d, 0.8, 90) for i, d in enumerate(corners)]
        + [board(i + 4, d, 1.1, 0) for i, d in enumerate(ends)],
        # Larger floor tags reduce foreshortening in the rear corners of side views.
        "checkBoards": [
            dict(board(i + 8, d, 0.65, 0), tagM=0.5, gapM=0.15, marginM=0.0625) for i, d in enumerate(corners)
        ],
    }


def tags(board):
    w, h = board["grid"]
    size, gap, margin = board["tagM"], board["gapM"], board["marginM"]
    if (
        min(w, h) < 1
        or board["firstId"] < 0
        or board["firstId"] + w * h > 587
        or not (size > 0 and gap >= 0 and margin > 0)
    ):
        raise ValueError("Invalid AprilGrid dimensions or ID range")
    yaw, tilt = np.deg2rad([board.get("yawDeg", 90), board.get("tiltDeg", 0)])
    x, y = np.cos(yaw), np.sin(yaw)
    # Viewed from the car. The horizontal axis points right on the print.
    axes = np.array([[y, -x, 0], [-x * np.cos(tilt), -y * np.cos(tilt), -np.sin(tilt)]])
    center = np.asarray(board.get("centerM", [0, 0, 0]), float)
    if center.shape != (3,) or not np.isfinite([*center, yaw, tilt, size, gap, margin]).all():
        raise ValueError("Invalid board position")
    for row in range(h):
        for col in range(w):
            tag = board["firstId"] + row * w + col
            top_left = (size + gap) * np.array([col, row])
            corners = top_left + size * np.array([[0, 0], [1, 0], [1, 1], [0, 1]])
            local = corners - ((size + gap) * np.array([w, h]) - gap) / 2
            yield (
                tag,
                top_left + margin,
                local @ axes + center if "centerM" in board else np.column_stack((local, np.zeros(4))),
            )


def tag_map(boards):
    result = {}
    for index, board in enumerate(boards):
        for tag, _, xyz in tags(board):
            if tag in result:
                raise ValueError(f"Duplicate tag ID {tag}")
            result[tag] = (index, xyz)
    return result


def initialize(root, vehicle):
    v = json.loads(vehicle.read_text())["vehicle"]
    half = np.array([v["frontOverhangM"] + v["wheelbaseM"] + v["rearOverhangM"], v["bodyWidthM"]]) / 2
    job = layout(half)
    folder = root / "targets"
    root.mkdir(parents=True, exist_ok=False)
    folder.mkdir()
    family = dictionary()
    for board in [job["intrinsicBoard"], *job["boards"], *job["checkBoards"]]:
        size, gap = board["tagM"], board["gapM"]
        dim = np.array(board["grid"]) * (size + gap) - gap + 2 * board["marginM"]
        scale = 2000
        image = np.full(tuple(np.rint(dim[::-1] * scale).astype(int)), 255, np.uint8)
        pixels = round(size * scale)
        make = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
        for tag, tl, _ in tags(board):
            x, y = np.rint(tl * scale).astype(int)
            image[y : y + pixels, x : x + pixels] = make(family, tag, pixels)
        path = folder / f"board-{board['firstId']:03d}.png"
        if not cv2.imwrite(str(path), image):
            raise OSError(f"Cannot write {path}")
        print(path, "print width x height (mm)", np.round(dim * 1000, 2))
    (root / "layout.json").write_text(json.dumps(job, indent=2) + "\n")
    for name in NAMES:
        for phase in ("intrinsics", "rig", "check"):
            (root / phase / name.lower()).mkdir(parents=True)


def detect(image, known):
    family = dictionary()
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(family, cv2.aruco.DetectorParameters())
        corners, ids, _ = detector.detectMarkers(image)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(image, family)
    result = {}
    if ids is None:
        return result
    for tag, pts in zip(ids.ravel().tolist(), corners):
        if tag not in known:
            continue
        if tag in result:
            raise ValueError(f"Ambiguous duplicate detection of tag {tag}")
        pts = pts.reshape(-1, 2)
        window = min(5, int(np.min(np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)) / 10))
        if window < 1 or np.minimum(pts, np.array(image.shape[::-1]) - 1 - pts).min() <= window:
            continue
        refined = cv2.cornerSubPix(image, pts.copy(), (window, window), (-1, -1), (3, 30, 0.01))
        if np.max(np.linalg.norm(refined - pts, axis=1)) <= window:
            result[tag] = refined.astype(float)
    return result


def observations(directory, boards, expected=None, detector=detect):
    known = tag_map(boards)
    views = []
    rejected = []
    for path in sorted(directory.iterdir()):
        if path.suffix.lower() not in (".png", ".jpg", ".jpeg", ".bmp", ".tiff", ".tif"):
            continue
        image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if image is None:
            raise ValueError(f"Cannot read {path}")
        size = list(image.shape[::-1])
        if expected is not None and size != expected:
            raise ValueError(f"Resolution mismatch for {path}, expected {expected}")
        expected = size
        found = detector(image, known)
        if not found:
            rejected.append(path.name)
            continue
        views.append(
            (
                path.name,
                {tag: (known[tag][0], np.column_stack((known[tag][1], uv))) for tag, uv in found.items()},
            )
        )
    if not views:
        raise ValueError(f"No usable AprilGrid detections in {directory}")
    return expected, views, rejected


def capture(root, phase, inputs, camera, size, count, interval, input_format="video"):
    if phase == "intrinsics":
        if len(inputs) != 1 or camera not in NAMES:
            raise ValueError("Intrinsic capture needs one input and --camera")
        names = (camera,)
    else:
        if len(inputs) != 4 or camera:
            raise ValueError("Supply four inputs in front/right/back/left order")
        names = NAMES
    if count < 1 or interval < 1 or min(size) < 2 or max(size) > 8192:
        raise ValueError("Invalid capture count, interval or dimensions")
    folders = [root / phase / name.lower() for name in names]
    if not all(folder.is_dir() for folder in folders):
        raise ValueError("Initialize the survey with init before capturing images")
    last = max(
        (int(p.stem) for folder in folders for p in folder.glob("*.png") if p.stem.isdecimal()), default=-1
    )

    def save(index, group):
        if any(img is None or list(img.shape[1::-1]) != size for img in group):
            raise ValueError("Image resolution differs from requested --size")
        for folder, img in zip(folders, group):
            path = folder / f"{last + 1 + index:06d}.png"
            ok, buffer = cv2.imencode(".png", img)
            if not ok:
                raise ValueError(f"Cannot encode {path}")
            with path.open("xb") as stream:
                stream.write(buffer.tobytes())
            print(path)

    if input_format == "nv12":
        w, h = size
        if (w | h) & 1:
            raise ValueError("NV12 needs even dimensions")
        stride = w * h * 3 // 2
        files = [np.memmap(Path(path), dtype=np.uint8, mode="r") for path in inputs]
        if any(f.size != files[0].size or f.size % stride for f in files):
            raise ValueError("NV12 files must contain equal numbers of complete frames")
        if (count - 1) * interval >= files[0].size // stride:
            raise ValueError("Not enough NV12 frames for requested capture")
        for index in range(count):
            offset = index * interval * stride
            save(index, [f[offset : offset + w * h].reshape(h, w) for f in files])
        return
    captures = []
    try:
        for path in inputs:
            device = cv2.VideoCapture(path)
            captures.append(device)
            if not device.isOpened():
                raise ValueError(f"Cannot open {path}")
            if path.startswith("/dev/"):
                device.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
                device.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
        for index in range(count):
            for _ in range(interval if index else 1):
                if not all(d.grab() for d in captures):
                    raise ValueError("Incomplete capture group")
            save(index, [d.retrieve()[1] for d in captures])
    finally:
        for device in captures:
            device.release()
