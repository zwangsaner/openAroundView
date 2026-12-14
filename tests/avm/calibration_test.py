"""Projection-ground-truth integration tests for the offline and online calibration paths."""

import argparse
import json
import subprocess
import sys
import tempfile
from copy import deepcopy
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from tools.avm.calibration import geometry, solver, targets

REFERENCE = ROOT / "simulation/isaac/quad-1080p/calibration.json"


def directions(camera, rect=None):
    """Independent equidistant renderer for the reference rig with zero distortion."""
    x, y, w, h = rect or (0, 0, *camera["imageSize"])
    row, col = np.mgrid[y : y + h, x : x + w].astype(np.float32)
    fx, fy, cx, cy = camera["intrinsics"]
    a, b = (col - cx) / fx, (row - cy) / fy
    theta = np.hypot(a, b)
    scale = np.sinc(theta / np.pi)
    return np.dstack([a * scale, b * scale, np.cos(theta)]) @ np.float32(camera["worldFromOptical"]).T


def error_deg(a, b):
    return np.rad2deg(np.linalg.norm(cv2.Rodrigues(np.array(a) @ np.array(b).T)[0]))


def road_texture(mode):
    if mode not in ("markings", "parallel", "sparse", "stripes", "distant"):
        texture = np.random.default_rng(7).integers(0, 256, (1500, 1500), np.uint8)
        texture = cv2.GaussianBlur(texture, (5, 5), 1)
        texture = cv2.convertScaleAbs(texture, alpha=2.5, beta=-190)
        if mode.startswith("mixed"):
            # Rear/right has only a longitudinal line, with no endpoints
            # in the overlap. The other three corners have 2D texture.
            texture[:750, :800] = 100
            cv2.line(texture, (0, 618), (799, 618), 210, 6)
        return texture
    road = np.full((1500, 1500), 100, np.uint8)
    if mode in ("stripes", "distant"):
        # Each overlap contains one continuous longitudinal line only. Texture
        # well outside the overlap supplies independent motion in all views.
        offset = 195 if mode == "distant" else 132
        for y in (750 - offset, 750 + offset):
            cv2.line(road, (0, y), (1499, y), 210, 6)
        for x in range(0, 1500, 52):
            for y0, y1 in ((0, 480), (717, 783), (1020, 1499)):
                cv2.rectangle(road, (x, y0), (x + 15, y1), 170, -1)
        return road
    for sign in (-1, 1):
        for distance in (100, 164):
            y = 750 + sign * distance
            if mode == "sparse":
                for x in range(33 if distance == 100 else 20, 1500, 125):
                    cv2.circle(road, (x, y), 6, 210, -1)
            else:
                cv2.line(road, (0, y), (1499, y), 210, 6)
                if mode == "markings":
                    for x in range(20, 1500, 90):
                        cv2.line(road, (x, y - 16), (x, y + 16), 210, 5)
    return road


def make_replay(root, mode="shift", hidden=(), scene=False, subframes=1, switch_frame=None):
    rig = json.loads(REFERENCE.read_text())
    for c in rig["cameras"].values():
        c["imageSize"] = [960, 540]
        fx, fy, cx, cy = c["intrinsics"]
        c["intrinsics"] = [fx / 2, fy / 2, (cx - 0.5) / 2, (cy - 0.5) / 2]
    nominal = deepcopy(rig)
    markings = mode in ("markings", "parallel", "sparse", "stripes", "distant")
    mount = nominal["cameras"]["RIGHT" if markings or mode == "mixed_right" else "FRONT"]
    if mode not in ("aligned", "tilt", "bank"):
        angle = [0.0, 0.0, 2.0] if mode == "excess" else [0.0, 0.8, 0.0]
        if markings or mode in ("mixed", "mixed_right"):
            angle = [0.0, 0.0, 0.6]
        if mode == "distant":
            angle = [0.0, 0.22, 0.0]
        r = cv2.Rodrigues(np.deg2rad(np.array(angle)))[0]
        mount["worldFromOptical"] = (r @ mount["worldFromOptical"]).tolist()
    (root / "calibration.json").write_text(json.dumps(nominal))
    texture = road_texture(mode)
    if scene:
        # A textured wall above the horizon, unrelated to the paint. Its
        # appearance repeats on a second traversal of the eight positions.
        wall = np.random.default_rng(17).integers(32, 224, (240, 2048), np.uint8)
        wall = cv2.GaussianBlur(wall, (7, 5), 1.5)
    n = 30 if mode.startswith("mixed") else {"sparse": 20, "stripes": 16}.get(mode, 14)
    switch = {"shift": 10, "transient": 6, "stripes": 12}.get(mode)
    if switch_frame is not None:
        switch = switch_frame
    for name, c in rig["cameras"].items():
        frozen = mode == "frozen_gain" or (mode == "frozen_one" and name == "LEFT")
        with (root / (name.lower() + ".nv12")).open("wb") as stream:
            for frame in range(n * subframes):
                i = frame // subframes
                if frame % subframes == 0 and i in (0, switch):
                    lens = c if i == 0 else nominal["cameras"][name]
                    d = directions(lens)
                    ori = np.float32(c["cameraWorld"])
                    # Change the relative road plane without moving a camera mount.
                    tilt = -np.tan(np.deg2rad(0.30))
                    normal = np.float32([tilt if mode == "tilt" else 0, tilt if mode == "bank" else 0, 1])
                    depth = -(normal @ ori) / np.minimum(-0.01, d @ normal)
                    ground = ori[:2] + depth[:, :, None] * d[:, :, :2]
                    uv = np.float32(ground * 60 + 750)
                    if scene:
                        sky = d[:, :, 2] > 0
                        col = np.arctan2(d[:, :, 1], d[:, :, 0]) * (2048 / (2 * np.pi))
                        row = d[:, :, 2] * 400
                offset = 0 if mode == "repeat" or frozen else frame * 12 / subframes
                if mode.startswith("mixed"):
                    offset = i * 6
                y = cv2.remap(texture, uv[:, :, 0] + offset, uv[:, :, 1], cv2.INTER_LINEAR)
                if i < len(hidden) and hidden[i] == name:
                    # Remove paint only, retaining independent motion elsewhere.
                    lane = 195 if mode == "distant" else 132
                    y[np.abs(np.abs(uv[:, :, 1] - 750) - lane) < 10] = 100
                if scene:
                    sky_image = cv2.remap(
                        wall,
                        col + 13 * ((frame / subframes) % 8),
                        row,
                        cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_WRAP,
                    )
                    y[sky] = sky_image[sky]
                if frozen:
                    y = cv2.add(y, 6 * i)
                if mode == "blank":
                    y.fill(100)
                stream.write(y.tobytes())
                stream.write(bytes([128]) * (y.size // 2))
    (root / "vehicle.csv").write_text(
        "time,gear,speed,steering,turn,avm,blindLeft,blindRight\n"
        + "".join(f"{i / 5},D,3.6,0,0,0,-1,-1\n" for i in range(n))
    )
    return rig


def replay(
    root,
    binary,
    mode,
    count=14,
    output=None,
    snapshot=False,
    view="bird",
    fps=5,
    reference=None,
    capture=None,
):
    args = [
        binary,
        "--replay",
        root,
        "--headless",
        "--view",
        view,
        "--input-format",
        "nv12",
        "--fps",
        str(fps),
        "--events",
        root / "events.jsonl",
        "--frames",
        str(count),
        "--online-calibration",
        mode,
    ]
    if output:
        args += ["--calibration-output", root / output]
    if reference:
        args += ["--calibration-reference", root / reference]
    if capture:
        args += ["--calibration-reference-output", root / capture]
    if snapshot:
        args += ["--snapshot", root / f"{mode}.png"]
    run = subprocess.run(args, capture_output=True, text=True, check=False)
    if run.returncode:
        raise RuntimeError(run.stderr)
    rows = [json.loads(row) for row in (root / "events.jsonl").read_text().splitlines()]
    return [row["calibration"] for row in rows if "calibration" in row]


def draw_board(image, camera, board, chart, pose=None):
    points = np.concatenate([p for _, _, p in targets.tags(board)])
    if pose is None:
        pose = geometry.optical_pose(camera)
    uv = geometry.project(camera, points, pose)
    x, y = np.maximum(0, np.floor(uv.min(axis=0)).astype(int) - 80)
    right, bottom = np.minimum(camera["imageSize"], np.ceil(uv.max(axis=0)).astype(int) + 80)
    if x >= right or y >= bottom:
        return
    rays = directions(camera, (x, y, right - x, bottom - y))
    axes = (points[[1, 3]] - points[0]) / board["tagM"]
    normal = np.cross(*axes)
    offset = np.array(camera["cameraWorld"]) - points[0]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = -(offset @ normal) / (rays @ normal)
        local = offset @ axes.T + (rays @ axes.T) * t[..., None] + board["marginM"]
    pixels = np.float32(local * 2000 - 0.5)
    valid = np.all((pixels >= 0) & (pixels < chart.shape[::-1]), axis=2) & (t > 0)
    warped = cv2.remap(chart, pixels, None, cv2.INTER_LINEAR)
    image[y:bottom, x:right][valid] = warped[valid]


def render_survey(root, job):
    cameras = json.loads(REFERENCE.read_text())["cameras"]
    for phase, key in (("rig", "boards"), ("check", "checkBoards")):
        boards = job[key]
        charts = [cv2.imread(str(root / "targets" / f"board-{b['firstId']:03d}.png"), 0) for b in boards]
        for i, (name, camera) in enumerate(cameras.items()):
            image = np.full(camera["imageSize"][::-1], 175, np.uint8)
            for j in (i, (i - 1) % 4, i + 4):
                if j < len(boards):
                    draw_board(image, camera, boards[j], charts[j])
            image = cv2.GaussianBlur(image, (5, 5), 0.9)
            assert cv2.imwrite(str(root / phase / name.lower() / "000.png"), image)


def lenses(exe, job):
    points = np.concatenate([p for _, _, p in targets.tags(job["intrinsicBoard"])])
    for model in ("EQUIDISTANT", "MEI"):
        camera = {
            "model": model,
            "imageSize": [1280, 960],
            "intrinsics": [410, 408, 640, 479],
            "distortion": [0.014, -0.003, 0.0002, -0.0001],
        }
        if model == "MEI":
            camera.update(intrinsics=[620, 615, 641, 477], xi=0.95)
        rng = np.random.default_rng(9)
        views = []
        for i in range(20):
            pose = rng.uniform(-0.5, 0.5, 6)
            pose[5] = rng.uniform(0.47, 0.75)
            uv = geometry.project(camera, points, pose)
            uv += rng.normal(0, 0.03, uv.shape)
            keep = ((uv >= 0) & (uv < camera["imageSize"])).all(axis=1).reshape(-1, 4).all(axis=1)
            views.append(np.column_stack((points, uv))[np.repeat(keep, 4)])
        fit, report = solver.fit_lens(exe, job, camera["imageSize"], views, model)
        print(model, report)
        assert report["holdoutPx"]["p95"] < 0.2
        uv = np.concatenate(views)[:, 3:]
        assert np.max(np.linalg.norm(geometry.rays(camera, uv) - geometry.rays(fit, uv), axis=1)) < 0.002


def render_intrinsics(root, job):
    rng = np.random.default_rng(47)
    board = job["intrinsicBoard"]
    chart = cv2.imread(str(root / "targets" / f"board-{board['firstId']:03d}.png"), 0)
    camera = json.loads(REFERENCE.read_text())["cameras"]["FRONT"]
    for i in range(24):
        pose = rng.uniform(-0.55, 0.55, 6)
        pose[3] *= 1.5
        pose[4] *= 0.7
        pose[5] = rng.uniform(0.43, 0.83)
        # Rotate the whole target around the camera to measure the working
        # periphery instead of extrapolating a ninth-degree radial polynomial.
        if i >= 16:
            yaw = np.deg2rad((1 if i % 2 else -1) * (63 + i % 6))
            orbit = cv2.Rodrigues(np.array([0.0, yaw, 0.0]))[0]
            pose[:3] = cv2.Rodrigues(orbit @ cv2.Rodrigues(pose[:3])[0])[0].ravel()
            pose[3:] = orbit @ [0, pose[4] * 0.5, 0.78]
        rot = cv2.Rodrigues(pose[:3])[0].T
        camera.update(worldFromOptical=rot, cameraWorld=-rot @ pose[3:])
        image = np.full(camera["imageSize"][::-1], 175, np.uint8)
        draw_board(image, camera, board, chart, pose)
        image = cv2.GaussianBlur(image, (5, 5), 0.9)
        _, data = cv2.imencode(".png", image)
        for name in targets.NAMES:
            (root / "intrinsics" / name.lower() / f"{i:04d}.png").write_bytes(data)


def offline(root, exe):
    def cli(*args, expected=0):
        run = subprocess.run(
            [sys.executable, "-m", "tools.avm.calibration", *args],
            cwd=ROOT,
            capture_output=True,
            text=True,
            check=False,
        )
        assert run.returncode == expected, run.stderr or run.stdout
        return run.stdout

    station = root / "station"
    cli("init", station)
    files = []
    for i, name in enumerate(targets.NAMES):
        path = root / (name + ".nv12")
        path.write_bytes(bytes([32 + i]) * 64 + bytes([128]) * 32)
        files.append(path)
    for i in range(2):
        cli("capture", station, "rig", "--input", *files, "--input-format", "nv12", "--size", "8", "8")
        for j, name in enumerate(targets.NAMES):
            image = station / "rig" / name.lower() / f"{i:06d}.png"
            assert np.all(cv2.imread(str(image), 0) == 32 + j)
    # Use a separate workspace for the resolution-checked survey.
    station = root / "survey"
    cli("init", station)
    job = json.loads((station / "layout.json").read_text())
    lenses(exe, job)
    render_survey(station, job)
    render_intrinsics(station, job)
    for name, options in (("surveyed", ["--known-intrinsics", REFERENCE]), ("estimated", [])):
        output = root / name
        cli("solve", station, output, "--solver", exe, *options)
        fit = json.loads((output / "fit.json").read_text())
        assert max(c["fitPx"]["p95"] for c in fit["extrinsics"]["cameras"].values()) < 1.5
        path = output / "calibration.json"
        rig = json.loads(path.read_text())
        reference = json.loads(REFERENCE.read_text())["cameras"]
        for side, c in rig["cameras"].items():
            assert error_deg(c["worldFromOptical"], reference[side]["worldFromOptical"]) < 0.3
            assert np.linalg.norm(np.array(c["cameraWorld"]) - reference[side]["cameraWorld"]) < 0.015
        result = json.loads(cli("verify", station, path))
        assert result["passed"] and len(result["seams"]) == 4
        print(name, "absolute P95 (mm)", [v["absoluteMm"]["p95"] for v in result["cameras"].values()])
        print(name, "seam P95 (mm)", [v["p95"] for v in result["seams"].values()])
        # A rigid 80 mm shift can leave the seams aligned. Independent checks must catch it.
        for c in rig["cameras"].values():
            c["cameraWorld"][0] += 0.08
        shifted = root / "shifted.json"
        shifted.write_text(json.dumps(rig))
        result = json.loads(cli("verify", station, shifted, expected=1))
        assert not result["passed"]
        assert min(v["absoluteMm"]["p95"] for v in result["cameras"].values()) > 65
    cli(
        "solve",
        station,
        root / "bad",
        "--solver",
        exe,
        "--known-intrinsics",
        REFERENCE,
        "--max-p95-px",
        "0.01",
        expected=2,
    )
    assert not (root / "bad").exists()


def selective_ground(root, binary):
    for case, side, index in (("mixed", "front", 0), ("mixed_right", "right", 1)):
        truth = make_replay(root, case)
        events = replay(root, binary, "auto", 30, case + ".json")
        (decision,) = [e for e in events if e["status"] == "accepted"]
        assert decision["model"] == "ground_yaw" and decision["yawCamera"] == side
        assert decision["informationSize"] == 12 and decision["informationRatio"] >= 1e-5
        assert decision["fitFrames"] == 5 and decision["checkFrames"] >= 3
        assert all(not e["seams"][1]["observable"] for e in events)
        assert decision["seams"][1]["edgeMatches"] >= 6
        if side == "right":
            assert decision["seams"][1]["medianMm"] >= 18
        assert abs(decision["yawDeltaDeg"] + 0.6) < 0.06
        assert all(a == 0 for i, a in enumerate(decision["correctionDeg"]) if i != index)
        result = json.loads((root / (case + ".json")).read_text())["cameras"]
        for name, c in truth["cameras"].items():
            assert error_deg(result[name]["worldFromOptical"], c["worldFromOptical"]) < 0.06

    make_replay(root, "mixed_pitch")
    rejected = replay(root, binary, "candidate", 16, "unsafe.json")
    assert rejected[14]["reason"] == "ground_observability"
    assert not any(any(e["correctionDeg"]) for e in rejected)
    assert not (root / "unsafe.json").exists()


def partial_markings(root, binary):
    alternated = ["FRONT", "BACK"] * 8
    truth = make_replay(root, "stripes", alternated)
    initial = (root / "calibration.json").read_bytes()
    events = replay(root, binary, "auto", 16, "partial.json")
    (decision,) = [e for e in events if e["status"] == "accepted"]
    # At 5 Hz, accelerated file replay gives the worker the unused frame time.
    assert decision["checkFrames"] == 3
    assert decision["yawCamera"] == "right" and abs(decision["yawDeltaDeg"] + 0.6) < 0.06
    assert decision["fitCoverage"] == decision["checkCoverage"] == 15
    assert decision["informationRank"] == decision["informationSize"] == 3
    for i, e in enumerate(events[:8]):
        omitted = 0 if i % 2 == 0 else 2
        assert e["visibleCameras"] == 15 ^ (1 << omitted)
        assert e["pairedSeams"] == (6 if omitted == 0 else 9)
        assert e["bearingDeg"][omitted] is None and e["tiltDeg"][omitted] is None
    assert events[14]["status"] == "rolled_back"
    (root / "calibration.json").write_text(json.dumps(truth))
    assert replay(root, binary, "auto", 8, "unsafe.json")[-1]["status"] == "verified"
    (root / "calibration.json").write_bytes(initial)

    # Even a camera with no usable paint must have independent images.
    with (root / "front.nv12").open("r+b") as stream:
        size = 960 * 540 * 3 // 2
        frozen = stream.read(size)
        stream.seek(6 * size)
        stream.write(frozen)
    assert replay(root, binary, "auto", 8, "unsafe.json")[6]["status"] == "repeated"

    # The last fit frame and the last validation frame add missing evidence.
    # No holdout may be moved into the fit to repair its observability.
    make_replay(root, "stripes", ["FRONT", "FRONT", "BACK"] * 2 + ["FRONT"] * 3 + ["BACK"])
    extra = replay(root, binary, "candidate", 10, "extended.json")
    assert extra[4]["reason"] == "marking_coverage" and extra[4]["informationRatio"] < 0.2
    assert extra[8]["reason"] == "marking_coverage" and extra[8]["informationRank"] == 2
    assert extra[9]["status"] == "accepted" and (extra[9]["fitFrames"], extra[9]["checkFrames"]) == (6, 4)

    # The two limits are independent. In each case the last useful
    # cross-check arrives after the original window has expired.
    for fps, speed, last in ((1, 2, 7), (5, 12, 10)):
        hidden = alternated if fps == 1 else ["FRONT", "FRONT", "BACK"] * 2 + ["FRONT"] * 4 + ["BACK"]
        make_replay(root, "stripes", hidden)
        csv = root / "vehicle.csv"
        csv.write_text(
            csv.read_text().splitlines()[0]
            + "\n"
            + "".join(f"{i / fps},D,{speed},0,0,0,-1,-1\n" for i in range(last + 1))
        )
        expired = replay(root, binary, "candidate", last + 1, "unsafe.json", fps=fps)
        assert expired[-2]["status"] == "validating"
        assert expired[-1]["reason"] == "marking_motion" and expired[-1]["fitFrames"] == 1

    for mask, reason in (
        (["FRONT"] * 7, "marking_coverage"),
        (alternated[:5] + ["BACK"] * 5, "marking_coverage"),
        (["RIGHT", "LEFT"] * 4, "marking_consensus"),
    ):
        make_replay(root, "stripes", mask)
        held = replay(root, binary, "auto", len(mask), "unsafe.json")
        assert any(e["status"] == "rejected" and e["reason"] == reason for e in held)
        assert not any(e["status"] == "verified" or any(e["correctionDeg"]) for e in held)
    assert not (root / "unsafe.json").exists()


def persistent_markings(root, binary):
    # With the opposite absent, two actual neighbouring seams still
    # constrain the middle camera, without a scene file.
    make_replay(root, "stripes", ["LEFT"] * 16)
    adjacent = replay(root, binary, "auto", 16, "adjacent.json")
    (decision,) = [s for s in adjacent if s["status"] == "accepted"]
    assert decision["model"] == "adjacent_yaw" and decision["yawCamera"] == "right"
    assert abs(decision["yawDeltaDeg"] + 0.6) < 0.06
    assert decision["fitCoverage"] == decision["checkCoverage"] == 3
    assert adjacent[14]["status"] == "rolled_back"

    # Pitch on a distant stripe can mimic an admissible yaw even when
    # both neighbouring cameras agree. The paired widths must veto it.
    make_replay(root, "distant", ["LEFT"] * 14)
    distant = replay(root, binary, "candidate", 14, "unsafe.json")
    assert distant[0]["visibleCameras"] == 7 and distant[0]["bearingDeg"][1] > 0.4
    assert not any(e["status"] in ("accepted", "verified") for e in distant)
    assert not (root / "unsafe.json").exists()

    # Save only features from a separate full-paint verified pass.
    truth = make_replay(root, "stripes", scene=True)
    (root / "calibration.json").write_text(json.dumps(truth))
    captured = replay(root, binary, "auto", 8, "unsafe.json", capture="wall.bin")
    assert captured[-1]["status"] == "verified" and captured[-1]["learnedReference"]
    assert (root / "wall.bin").is_file()
    damaged = bytearray((root / "wall.bin").read_bytes())
    damaged[len(damaged) // 2] ^= 1
    (root / "corrupt.bin").write_bytes(damaged)
    try:
        replay(root, binary, "auto", 8, "unsafe.json", reference="corrupt.bin")
    except RuntimeError as exc:
        assert "Invalid scene reference" in str(exc)
    else:
        raise AssertionError("Damaged scene reference accepted")

    # Learn in memory, then physically rotate the right camera on the
    # second pass. Keep the initial calibration and use no reference file.
    make_replay(root, "stripes", [None] * 8 + ["RIGHT"] * 8, scene=True, switch_frame=8)
    (root / "calibration.json").write_text(json.dumps(truth))
    learned = replay(root, binary, "candidate", 16, "learned.json")
    assert learned[7]["learnedReference"] and learned[-1]["model"] == "scene_yaw"
    assert learned[-1]["status"] == "accepted" and abs(learned[-1]["yawDeltaDeg"] - 0.6) < 0.06

    # At 15 fps the projection worker can prepare maps between the 5 Hz
    # observations even in unpaced headless playback. Do not reuse any
    # of the eight reference positions to wait for the worker.
    make_replay(root, "stripes", ["RIGHT"] * 16, scene=True, subframes=3)
    cold = replay(root, binary, "auto", 30, "unsafe.json", fps=15)
    assert len(cold) == 10
    assert not any(e["status"] in ("accepted", "verified") for e in cold)
    registered = replay(root, binary, "auto", 48, "visual.json", fps=15, reference="wall.bin")
    assert len(registered) == 16
    (decision,) = [s for s in registered if s["status"] == "accepted"]
    assert decision["model"] == "scene_yaw" and decision["yawCamera"] == "right"
    assert abs(decision["yawDeltaDeg"] + 0.6) < 0.06
    assert [s["sceneIndex"] for s in registered[:8]] == list(range(8))
    assert all(s["bearingDeg"][1] is None for s in registered[:8])
    assert registered[14]["status"] == "rolled_back"
    # Losing the elevated features in just one held-out frame is a veto.
    size = 960 * 540 * 3 // 2
    with (root / "right.nv12").open("r+b") as f:
        f.seek(6 * 3 * size)
        f.write(bytes([100]) * 960 * 100)
    failed = replay(root, binary, "auto", 27, "unsafe.json", fps=15, reference="wall.bin")
    assert failed[6]["reason"] == "scene_validation"
    make_replay(root, "stripes", ["RIGHT"] * 16)
    unmatched = replay(root, binary, "auto", 10, "unsafe.json", reference="wall.bin")
    assert not any(any(e["correctionDeg"]) for e in unmatched)
    assert not (root / "unsafe.json").exists()


def weak_texture(root, binary):
    truth = make_replay(root, "stripes")
    initial = (root / "calibration.json").read_bytes()
    monitor = replay(root, binary, "monitor", 8)
    assert all("model" not in e and not any(e["correctionDeg"]) for e in monitor)
    events = replay(root, binary, "auto", 16, "stripe.json")
    assert events[0]["reason"] == "marking_motion"
    assert not any(s["observable"] for s in events[0]["seams"])
    accepted = [e for e in events if e["status"] == "accepted"]
    assert len(accepted) == 1
    decision = accepted[0]
    assert decision["model"] == "marking_yaw" and decision["yawCamera"] == "right"
    assert decision["fitFrames"] == 5 and decision["checkFrames"] >= 3
    assert abs(decision["yawDeltaDeg"] + 0.6) < 0.06
    assert events[14]["status"] == "rolled_back" and not any(events[14]["correctionDeg"])
    # With no projection to build, the first bad observation arrives at
    # the boundary of the next five-frame fit. It must count toward rollback.
    candidate = replay(root, binary, "candidate", 16, "proposal.json")
    assert candidate[7]["status"] == "accepted" and candidate[14]["status"] == "rolled_back"
    applied = json.loads((root / "stripe.json").read_text())["cameras"]
    restored = json.loads((root / "stripe.2.json").read_text())["cameras"]
    for name, c in truth["cameras"].items():
        assert error_deg(applied[name]["worldFromOptical"], c["worldFromOptical"]) < 0.06
        assert np.allclose(
            restored[name]["worldFromOptical"], json.loads(initial)["cameras"][name]["worldFromOptical"]
        )
    assert (root / "calibration.json").read_bytes() == initial

    # Keep the pixels fixed and remove the injected orientation error.
    (root / "calibration.json").write_text(json.dumps(truth))
    aligned = replay(root, binary, "auto", 8, "unsafe.json")
    assert aligned[7]["status"] == "verified" and aligned[7]["model"] == "marking_yaw"
    assert aligned[7]["reason"] == "relative_yaw"
    assert aligned[7]["fitFrames"] == 5 and aligned[7]["checkFrames"] == 3
    assert not any(any(e["correctionDeg"]) for e in aligned)

    (root / "calibration.json").write_bytes(initial)
    # The first validation exposure contradicts the five training frames.
    # Never adapt the candidate on a held-out image.
    y_size = 960 * 540
    size = y_size * 3 // 2
    with (root / "right.nv12").open("r+b") as stream:
        stream.seek(12 * size)
        changed = stream.read(size)
        stream.seek(5 * size)
        original = stream.read(size)
        stream.seek(5 * size)
        stream.write(changed)
        stream.flush()
        transient = replay(root, binary, "candidate", 9, "unsafe.json")
        assert transient[5]["reason"] == "marking_validation"
        stream.seek(5 * size)
        stream.write(original)

    # Reuse a single camera's training image during validation with a new
    # exposure. Movement in the other three streams must not hide the freeze.
    with (root / "left.nv12").open("r+b") as stream:
        stream.seek(2 * size)
        frozen = np.frombuffer(stream.read(y_size), dtype=np.uint8)
        stream.seek(6 * size)
        stream.write(cv2.add(frozen, 18).tobytes())
    repeated = replay(root, binary, "auto", 10, "unsafe.json")
    assert repeated[5]["checkFrames"] == 1 and repeated[6]["status"] == "repeated"
    assert not any(any(e["correctionDeg"]) for e in repeated)

    # At 3.25 m from the centreline a small pitch projects to more than
    # 0.40 degrees of apparent yaw. The width gradient must veto this fit.
    make_replay(root, "distant")
    pitch = replay(root, binary, "auto", 10, "unsafe.json")
    assert pitch[0]["bearingDeg"][1] > 0.40 and pitch[4]["reason"] == "marking_pitch"
    assert not (root / "unsafe.json").exists()


def online(root, binary):
    truth = make_replay(root)
    original = (root / "calibration.json").read_bytes()
    monitor = replay(root, binary, "monitor", 10, snapshot=True)
    assert [s["drift"] for s in monitor[2]["seams"]] == [True, False, False, True]
    assert all(e["status"] == "monitoring" and not any(e["correctionDeg"]) for e in monitor)
    auto = replay(root, binary, "auto", output="adjusted.json")
    accepted = [i for i, event in enumerate(auto) if event["status"] == "accepted"]
    assert len(accepted) == 1 and 7 <= accepted[0] <= 9
    assert auto[accepted[0]]["checkFrames"] == accepted[0] - 4
    for event in auto[7 : accepted[0]]:
        assert event["reason"] == "projection_pending" and not any(event["correctionDeg"])
    assert auto[0]["seams"][0]["medianMm"] > 40
    assert all(event["seams"][0]["medianMm"] < 5 for event in auto[accepted[0] + 1 : 10])
    assert auto[12]["status"] == "rolled_back" and not any(auto[12]["correctionDeg"])
    assert auto[13]["seams"][0]["medianMm"] < 5
    corrected = json.loads((root / "adjusted.json").read_text())["cameras"]
    rolled_back = json.loads((root / "adjusted.2.json").read_text())["cameras"]
    for side, c in truth["cameras"].items():
        assert error_deg(corrected[side]["worldFromOptical"], c["worldFromOptical"]) < 0.05
        assert np.allclose(corrected[side]["cameraWorld"], c["cameraWorld"])
        assert np.allclose(corrected[side]["intrinsics"], c["intrinsics"])
        assert np.allclose(
            rolled_back[side]["worldFromOptical"], json.loads(original)["cameras"][side]["worldFromOptical"]
        )
    candidate = replay(root, binary, "candidate", 10, "calibration.json", snapshot=True)
    assert candidate[7]["status"] == "accepted"
    assert candidate[8]["seams"][0]["medianMm"] < 5
    assert candidate[8]["seams"][0]["nominalMedianMm"] > 40
    print("Front/right seam before and after (mm)", candidate[0]["seams"][0], candidate[8]["seams"][0])
    assert (root / "calibration.2.json").exists() and (root / "calibration.json").read_bytes() == original
    replay(root, binary, "auto", 10, snapshot=True)
    assert (root / "candidate.png").read_bytes() == (root / "monitor.png").read_bytes()
    assert (root / "auto.png").read_bytes() != (root / "monitor.png").read_bytes()

    csv = root / "vehicle.csv"
    csv.write_text(
        csv.read_text().splitlines()[0]
        + "\n"
        + "".join(f"{i / 5},D,3.6,0,0,{int(i >= 5)},-1,-1\n" for i in range(14))
    )
    replay(root, binary, "auto", view="auto")
    held = [json.loads(s) for s in (root / "events.jsonl").read_text().splitlines()]
    assert [x["frame"] for x in held if x["buttonPressed"]] == [5]
    assert all(x["view"] == "bird" for x in held[5:])
    assert np.allclose([x["poseXM"] for x in held], np.arange(14) / 5)
    switched = [x for x in held if x["calibration"]["status"] in ("accepted", "rolled_back")]
    assert [x["calibration"]["status"] for x in switched] == ["accepted", "rolled_back"]
    assert all(x["underbodyKnown"] == 0 for x in switched)
    csv.write_text("\n".join(csv.read_text().splitlines()[:2]) + "\n")
    stale = replay(root, binary, "auto", 9, "unsafe.json")
    assert stale[-1]["status"] == "motion_required"
    for case, status in (
        ("repeat", "repeated"),
        ("frozen_gain", "repeated"),
        ("frozen_one", "repeated"),
        ("parallel", "insufficient"),
        ("tilt", "rejected"),
        ("bank", "rejected"),
        ("blank", "insufficient"),
        ("aligned", "monitoring"),
        ("transient", "rejected"),
        ("excess", "rejected"),
    ):
        make_replay(root, case)
        events = replay(root, binary, "auto", 9, "unsafe.json")
        assert status in [e["status"] for e in events]
        if case in ("tilt", "bank"):
            assert events[4]["reason"] == "ground_plane"
        if case == "parallel":
            assert all(s["frameEdges"] >= 6 and not s["observable"] for s in events[0]["seams"])
        assert not any(any(e["correctionDeg"]) for e in events)
    assert not (root / "unsafe.json").exists()

    for case, count in (("markings", 12), ("sparse", 20)):
        truth = make_replay(root, case)
        out = f"{case}.json"
        events = replay(root, binary, "auto", count, out)
        accepted = [e for e in events if e["status"] == "accepted"]
        assert len(accepted) == 1 and accepted[0]["checkFrames"] >= 3
        assert all(1 <= e["groupSamples"] <= 3 for e in events)
        if case == "sparse":
            assert not any(all(s["frameObservable"] for s in e["seams"]) for e in events[:8])
            assert (
                sum(e["groupSamples"] > 1 and all(s["observable"] for s in e["seams"]) for e in events) >= 5
            )
        else:
            assert any(s["frameEdges"] for e in events[:8] for s in e["seams"])
        fitted = json.loads((root / out).read_text())["cameras"]
        for side, c in truth["cameras"].items():
            assert error_deg(fitted[side]["worldFromOptical"], c["worldFromOptical"]) < 0.06

    weak_texture(root, binary)
    selective_ground(root, binary)
    partial_markings(root, binary)
    persistent_markings(root, binary)


def board(root, service, client):
    truth = make_replay(root)
    output = root / "candidate.json"
    args = [
        service,
        "--listen",
        "127.0.0.1:0",
        "--once",
        "--software-codec",
        "--unpaced",
        "--replay",
        root,
        "--fps",
        "5",
        "--processing-width",
        "800",
        "--online-calibration",
        "candidate",
        "--calibration-output",
        output,
    ]
    with subprocess.Popen(args, stdout=subprocess.PIPE, text=True) as server:
        try:
            first = server.stdout.readline()
            assert first.startswith("Listening on "), first
            subprocess.run([client, root, "--board-stream", first.split()[-1]], timeout=20, check=True)
            assert server.wait(timeout=5) == 0
        finally:
            if server.poll() is None:
                server.terminate()
    # Projection was estimated on resized BGR, but the destination rig is native.
    cameras = json.loads(output.read_text())["cameras"]
    for name, c in truth["cameras"].items():
        assert cameras[name]["imageSize"] == c["imageSize"]
        assert np.allclose(cameras[name]["intrinsics"], c["intrinsics"])
        assert error_deg(cameras[name]["worldFromOptical"], c["worldFromOptical"]) < 0.1
    assert (root / "candidate.2.json").exists()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("offline", "online", "board", "state"))
    parser.add_argument("executable", type=Path)
    parser.add_argument("--client", type=Path)
    args = parser.parse_args()
    cv2.setNumThreads(2)
    with tempfile.TemporaryDirectory() as directory:
        if args.kind == "board":
            board(Path(directory), args.executable.resolve(), args.client.resolve())
        elif args.kind == "state":
            make_replay(Path(directory))
            subprocess.run([args.executable.resolve(), "calibration", directory], check=True)
        else:
            (offline if args.kind == "offline" else online)(Path(directory), args.executable.resolve())


if __name__ == "__main__":
    main()
