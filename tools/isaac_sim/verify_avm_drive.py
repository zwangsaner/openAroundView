"""Replay the RTX parking and lane fixtures and check the composed images against USD pose truth."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time

import cv2
import numpy as np

SIDES = ("front", "right", "back", "left")
LENGTH, WIDTH = 2.475, 1.125
from project_paths import REPOSITORY_ROOT

GUIDE_CONFIG = REPOSITORY_ROOT / "config/avm-vehicle.example.json"
COLORS = {"green": (125, 210, 90), "amber": (35, 190, 255), "red": (55, 65, 235)}


def require(test, message):
    if not test:
        raise ValueError(message)


def grab(path, index=0):
    cap = cv2.VideoCapture(str(path))
    try:
        cap.set(cv2.CAP_PROP_POS_FRAMES, index)
        ok, frame = cap.read()
        require(ok, f"Could not decode {path} frame {index}")
        return frame
    finally:
        cap.release()


def replay(binary, source, output, name, options=(), telemetry=None, video=False, inputs=None):
    paths = inputs or [source / f"{side}.avi" for side in SIDES]
    event_path = output / f"{name}.jsonl"
    cmd = [
        binary,
        "--headless",
        "--input",
        *paths,
        "--calibration",
        source / "calibration.json",
        "--telemetry",
        telemetry or source / "vehicle.csv",
        "--events",
        event_path,
        *options,
    ]
    if video:
        cmd += ["--output", output / f"{name}.avi"]
    subprocess.run(cmd, check=True, env={**os.environ, "SDL_AUDIODRIVER": "dummy"})
    return [json.loads(line) for line in event_path.read_text().splitlines()]


def local_point(point, pose):
    x, y, yaw = pose
    dx, dy = point[0] - x, point[1] - y
    return math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy


def bird(x, y, split=False):
    # Metric ground map fitted in either the main pane or the left half of the parking split.
    offset = 5 if split else 396
    return np.array((offset + (191.5 - 38 * y) * 488 / 384, 32 + (255.5 - 38 * x) * 650 / 512))


def rear_pixel(point, lens):
    yaw = math.atan2(lens["worldFromOptical"][1][2], lens["worldFromOptical"][0][2])
    pitch = math.radians(-16)
    direction = np.array(
        (math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch))
    )
    right = np.array((math.sin(yaw), -math.cos(yaw), 0))
    down = np.cross(direction, right)
    ray = np.array((*point, 0)) - lens["cameraWorld"]
    k = 320 / math.tan(math.radians(50)) / np.dot(direction, ray)
    return np.array(
        (
            502 + (319.5 - k * np.dot(right, ray)) * 778 / 640,
            65 + (239.5 + k * np.dot(down, ray)) * 584 / 480,
        )
    )


def target_pixels(frame, point, color, reference=None):
    x, y = np.rint(point).astype(int)
    require(
        4 <= x < frame.shape[1] - 4 and 4 <= y < frame.shape[0] - 4, f"Overlay outside screen at {x},{y}"
    )
    patch = frame[y - 4 : y + 5, x - 4 : x + 5].astype(float)
    match = np.linalg.norm(patch - color, axis=2) < 64
    if reference is not None:
        old = reference[y - 4 : y + 5, x - 4 : x + 5].astype(float)
        match &= np.linalg.norm(patch - old, axis=2) > 40
    return int(match.sum())


def reverse_point(distance, steer, side, config):
    vehicle = config["vehicle"]
    rear_overhang = vehicle["rearOverhangM"]
    axle_x = (rear_overhang - vehicle["wheelbaseM"] - vehicle["frontOverhangM"]) / 2
    edge = side * (vehicle["bodyWidthM"] / 2 + config["guides"]["sideMarginM"])
    k = math.tan(math.radians(steer)) / vehicle["wheelbaseM"]
    a = -distance * k
    arc_x, arc_y = (math.sin(a) / k, (1 - math.cos(a)) / k) if k else (-distance, 0)
    return (
        arc_x + axle_x - rear_overhang * math.cos(a) - edge * math.sin(a),
        arc_y - rear_overhang * math.sin(a) + edge * math.cos(a),
    )


def check_guides(output, rig, scale):
    config = json.loads(GUIDE_CONFIG.read_text())
    result = []
    for tick, steer in [(94, 22), (112, -22)]:
        i = tick * scale
        off = grab(output / "guide-off.avi", i)
        for mode in ("static", "dynamic"):
            image = grab(output / f"guide-{mode}.avi", i)
            hits = []
            for side in (-1, 1):
                p = reverse_point(2.4, steer if mode == "dynamic" else 0, side, config)
                for pixel in (bird(*p, split=True), rear_pixel(p, rig["BACK"])):
                    hits.append(target_pixels(image, pixel, COLORS["green"], off))
            require(min(hits) > 0, f"Missing {mode} line in reverse at {steer} degrees: {hits}")
            result.append(dict(frame=i, mode=mode, steering=steer, matchedPixels=hits))
    return result


def check_marker(output, truth, events, scale):
    require(events[0]["underbodyKnown"] == 0, "Starting footprint should be unknown")
    require(
        events[60 * scale]["underbodyKnown"] > 0.95, "Ground observations did not fill the footprint"
    )
    errors = []
    for tick in (36, 40, 44, 48, 52, 56, 105, 110, 115, 119):
        i = tick * scale
        p = local_point(truth["marker"], truth["poses"][i])
        require(abs(p[0]) < LENGTH and abs(p[1]) < WIDTH, "Expected marker under body")
        expected = bird(*p)
        x, y = np.rint(expected).astype(int)
        frame = grab(output / "terrain.avi", i)
        patch = frame[y - 25 : y + 26, x - 24 : x + 25]
        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
        marked = cv2.inRange(hsv, (141, 100, 105), (178, 255, 255))
        rows, cols = np.nonzero(marked)
        require(len(rows) > 100, f"Historical marker missing in frame {i}")
        actual = np.array((x - 24 + cols.mean(), y - 25 + rows.mean()))
        error = float(np.linalg.norm(expected - actual) / (38 * 650 / 512))
        require(error < 0.22, f"Historical marker is {error:.3f} m off at frame {i}")
        opaque = grab(output / "guide-off.avi", i)
        bx, by = np.rint(bird(*p, split=True)).astype(int)
        opaque_crop = cv2.cvtColor(opaque[by - 13 : by + 14, bx - 10 : bx + 11], cv2.COLOR_BGR2HSV)
        require(
            cv2.countNonZero(cv2.inRange(opaque_crop, (141, 100, 105), (178, 255, 255))) < 20,
            "Control view unexpectedly showed the marker inside the opaque vehicle",
        )
        errors.append(round(error, 4))
    return errors


def check_dvr(source, directory, expected_count):
    files = sorted(directory.glob("osv-dvr-*.avi"))
    require(
        len(files) > 1 and not list(directory.glob("*.partial.avi")), "DVR segmentation/finalization"
    )
    segments = []
    for path in files:
        cap = cv2.VideoCapture(str(path))
        segments.append(round(cap.get(cv2.CAP_PROP_FRAME_COUNT)))
        require(
            (cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) == (1280, 720),
            "DVR resolution",
        )
        cap.release()
    output = grab(files[0])
    error = []
    for i, side in enumerate(SIDES):
        ref = cv2.resize(grab(source / f"{side}.avi"), (480, 360))
        x, y = (i % 2) * 640 + 80, (i // 2) * 360
        crop = output[y + 45 : y + 315, x + 30 : x + 450]
        error.append(round(float(np.mean(cv2.absdiff(crop, ref[45:315, 30:450]))), 2))
    require(
        sum(segments) == expected_count and max(error) < 6,
        "Raw DVR frames differ from camera recordings",
    )
    return dict(segmentFrames=segments, rawMeanAbsoluteError=error)


def check_lane(binary, source, output):
    truth = json.loads((source / "truth.json").read_text())
    counts = {}
    for variant in ("lane", "lane-indicator", "lane-slow"):
        with (source / "vehicle.csv").open() as f:
            reader = csv.DictReader(f)
            rows = list(reader)
        if variant != "lane":
            field, value = ("turn", "1") if variant == "lane-indicator" else ("speed", "45")
            for row in rows:
                row[field] = value
        telemetry = output / f"{variant}.csv"
        with telemetry.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        events = replay(binary, source, output, variant, telemetry=telemetry, video=variant == "lane")
        require(len(events) == len(truth["poses"]), "Incomplete lane replay")
        counts[variant] = [e["frame"] for e in events if e["lane"] == -1]
        require(all(e["lane"] <= 0 for e in events), "Warning on opposite side")
    require(counts["lane"] and not counts["lane-indicator"] and not counts["lane-slow"], "LDWS gating")
    edge = truth["leftLaneY"] - truth.get("laneWidth", 0.12) / 2
    clearance = [
        edge - y - LENGTH * math.sin(yaw) - WIDTH * math.cos(yaw) for _, y, yaw in truth["poses"]
    ]
    cross = next(i for i, v in enumerate(clearance) if v <= 0)
    tick = (cross - 1) + clearance[cross - 1] / (clearance[cross - 1] - clearance[cross])
    lead = (tick - counts["lane"][0]) / truth["fps"]
    require(0.49 <= lead <= 0.85, f"Lane warning lead {lead:.3f}s")
    return dict(
        sets=len(clearance),
        firstFrame=counts["lane"][0],
        crossingTime=tick / truth["fps"],
        advanceSeconds=round(lead, 3),
        indicatedWarnings=len(counts["lane-indicator"]),
        lowSpeedWarnings=len(counts["lane-slow"]),
    )


def contact_sheet(output, cells):
    sheet = np.full((len(cells) // 3 * 216, 3 * 352, 3), 32, np.uint8)
    for k, (video, frame, title) in enumerate(cells):
        im = grab(output / f"{video}.avi", frame)
        x, y = k % 3 * 352, k // 3 * 216
        sheet[y : y + 182, x : x + 352] = cv2.resize(im, (352, 182), interpolation=cv2.INTER_AREA)
        cv2.putText(
            sheet,
            title,
            (x + 8, y + 204),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (240, 243, 245),
            1,
            cv2.LINE_AA,
        )
    require(cv2.imwrite(str(output / "views.jpg"), sheet), "Contact sheet write failed")


def verify(binary, source, lane, output):
    output.mkdir(parents=True, exist_ok=False)
    truth = json.loads((source / "truth.json").read_text())
    rig = json.loads((source / "calibration.json").read_text())["cameras"]
    fps = truth["fps"]
    scale = fps // 15
    require(fps in (15, 30) and len(truth["poses"]) == 137 * scale, "Expected the parking drive")
    record = output / "dvr"
    record.mkdir()
    started = time.perf_counter()
    auto = replay(
        binary,
        source,
        output,
        "automatic",
        ["--record", record, "--segment-seconds", "2", "--audio"],
        video=True,
    )
    replay_fps = len(auto) / (time.perf_counter() - started)
    require(
        len(auto) == 137 * scale and all(e["valid"] for e in auto), "Missing cameras or vehicle samples"
    )
    for start, end, mode in [
        (0, 16, "bird"),
        (16, 62, "split-front"),
        (62, 81, "split-orbit-right"),
        (81, 120, "split-rear"),
        (120, 124, "split-front"),
        (124, 125, "bird"),
        (125, 137, "standby"),
    ]:
        require(
            all(e["view"] == mode for e in auto[start * scale : end * scale]),
            f"Automatic {mode} at step {start}",
        )
    require(
        all(e["blindRight"] for e in auto[62 * scale : 81 * scale])
        and not any(e["blindLeft"] for e in auto),
        "BSD states",
    )
    require(
        any(e["moving"] for e in auto[1 : 16 * scale])
        and any(e["audioQueued"] for e in auto[1 : 16 * scale]),
        "MOD/audio",
    )
    require(
        auto[16 * scale]["wheel"] != auto[17 * scale]["wheel"] and auto[0]["wheel"] == auto[1]["wheel"],
        "Wheel motion",
    )
    cues = output / "gallery.txt"
    views = [
        (0, "bird"),
        (4, "front"),
        (8, "right"),
        (12, "rear"),
        (16, "left"),
        (20, "wide-front"),
        (24, "wide-rear"),
        (28, "orbit-front"),
        (30, "orbit-right"),
        (32, "orbit-rear"),
        (34, "orbit-left"),
        (36, "terrain"),
        (61, "auto"),
    ]
    cues.write_text(
        "".join(f"{n / 15:.9f} {v} dynamic 0\n" for n, v in views)
        + f"{103 / 15:.9f} auto static 0\n{109 / 15:.9f} auto dynamic 0\n{116 / 15:.9f} auto off 0\n"
    )
    gallery = replay(binary, source, output, "gallery", ["--controls", cues], video=True)
    for n, v in views[:-1]:
        require(gallery[n * scale]["view"] == v, f"Manual view {v}")
        require(grab(output / "gallery.avi", n * scale)[80:650, 400:880].std() > 7, f"Empty {v} pixels")
    for mode in ("off", "static", "dynamic"):
        replay(
            binary,
            source,
            output,
            "guide-" + mode,
            ["--view", "split-rear", "--guides", mode, "--vehicle-config", GUIDE_CONFIG],
            video=True,
        )
    guide = check_guides(output, rig, scale)
    terrain_events = replay(binary, source, output, "terrain", ["--view", "terrain"], video=True)
    terrain = check_marker(output, truth, terrain_events, scale)
    loop_events = output / "loop.jsonl"
    loop_cues = output / "loop-cues.txt"
    loop_cues.write_text("8 orbit-right off 20\n")
    subprocess.run(
        [
            binary,
            "--replay",
            source,
            "--loop",
            "--headless",
            "--frames",
            str(len(auto) + 3),
            "--controls",
            loop_cues,
            "--events",
            loop_events,
        ],
        check=True,
    )
    loop = [json.loads(line) for line in loop_events.read_text().splitlines()]
    require(
        len(loop) == len(auto) + 3 and all(b["time"] > a["time"] for a, b in zip(loop, loop[1:])),
        "Replay loop time continuity",
    )
    require(
        loop[len(auto) - 1]["view"] == "orbit-right" and loop[len(auto) - 1]["guides"] == 0,
        "Applied scripted controls during the first lap",
    )
    require(
        all(e["gear"] == "P" and e["view"] == "bird" and e["guides"] == 2 and e["underbodyKnown"] == 0
            for e in loop[-3:]),
        "Restored initial controls, vehicle signals and terrain at loop boundary",
    )
    sonar = []
    for i, key in [(88, "green"), (103, "amber"), (112, "red")]:
        distance = max(0.26, 1.8 - (i - 85) * 0.05)
        point = (-LENGTH - distance, -0.25 * WIDTH)
        frame = grab(output / "guide-off.avi", i * scale)
        for screen in (bird(*point, split=True), rear_pixel(point, rig["BACK"])):
            require(target_pixels(frame, screen, COLORS[key]) > 0, f"Rear sonar wall {key}")
        sonar.append(key)
    with tempfile.TemporaryDirectory(prefix="osv-avm-orbit-") as scratch:
        inputs = []
        for side in SIDES:
            path = Path(scratch) / (side + ".png")
            require(cv2.imwrite(str(path), grab(source / (side + ".avi"))), "Still frame")
            inputs.append(path)
        rotation = output / "rotation.txt"
        steps = 36 * scale
        rotation.write_text(
            "".join(f"{i / fps:.9f} orbit-rear off {i * 360 / steps}\n" for i in range(steps + 1))
        )
        with (source / "vehicle.csv").open() as f:
            parked = next(csv.DictReader(f))
        held = Path(scratch) / "parked.csv"
        with held.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=parked.keys())
            writer.writeheader()
            writer.writerows({**parked, "time": i / fps} for i in range(steps + 1))
        replay(
            binary,
            source,
            output,
            "rotation",
            ["--controls", rotation, "--fps", str(fps), "--frames", str(steps + 1)],
            inputs=inputs,
            telemetry=held,
            video=True,
        )
        a = grab(output / "rotation.avi")[80:630, 250:1030]
        b = grab(output / "rotation.avi", steps)[80:630, 250:1030]
        # A parked rig and identical inputs isolate changes in the virtual camera.
        closure = float(cv2.absdiff(a, b).mean())
        yaw_changes = [
            float(cv2.absdiff(a, grab(output / "rotation.avi", i * scale)[80:630, 250:1030]).mean())
            for i in (9, 18, 27)
        ]
        require(
            closure < 2.0 and min(yaw_changes) > 6, f"Orbit closure or heading: {closure}, {yaw_changes}"
        )
    dvr = check_dvr(source, record, len(auto))
    ldws = check_lane(binary, lane, output)
    cells = [
        ("gallery", 5, "Front"),
        ("gallery", 9, "Right"),
        ("gallery", 13, "Rear"),
        ("gallery", 17, "Left"),
        ("gallery", 21, "Three-panel wide front"),
        ("gallery", 29, "3D - front"),
        ("rotation", 9, "3D - quarter turn"),
        ("automatic", 68, "Right indicator + blind spot"),
        ("gallery", 44, "Underbody - surveyed marker"),
        ("automatic", 94, "Reverse - steer left"),
        ("automatic", 112, "Reverse - steer right"),
        ("lane", ldws["firstFrame"], "Lane departure - 54 km/h"),
    ]
    contact_sheet(output, [(v, i if v == "lane" else i * scale, title) for v, i, title in cells])
    subprocess.run(
        [
            "ffmpeg",
            "-hide_banner",
            "-loglevel",
            "error",
            "-i",
            str(output / "gallery.avi"),
            "-i",
            str(output / "rotation.avi"),
            "-i",
            str(output / "lane.avi"),
            "-filter_complex",
            "[0:v][1:v][2:v]concat=n=3:v=1:a=0[v]",
            "-map",
            "[v]",
            "-c:v",
            "libx264",
            "-threads",
            "2",
            "-crf",
            "19",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(output / "avm-replay.mp4"),
        ],
        check=True,
    )
    times = [e["processingMs"] for e in auto]
    report = dict(
        parkingSets=len(auto),
        laneSets=ldws["sets"],
        cameras=4,
        captureFps=fps,
        orbitClosureMeanError=round(closure, 3),
        underbodyErrorMetres=terrain,
        underbodyCoverageAtRest=auto[0]["underbodyKnown"],
        underbodyCoverageAtFourSeconds=auto[60 * scale]["underbodyKnown"],
        reverseGuideMatches=guide,
        sonarColors=sonar,
        movingParkedFrames=sum(e["moving"] > 0 for e in auto[: 16 * scale]),
        blindRightFrames=sum(e["blindRight"] for e in auto),
        lane=ldws,
        dvr=dvr,
        processingP50Ms=round(float(np.median(times)), 2),
        processingP95Ms=round(float(np.percentile(times, 95)), 2),
        automaticSwitchFrameMaxMs=round(
            max(e["processingMs"] for before, e in zip(auto, auto[1:]) if e["view"] != before["view"]), 2
        ),
        offlineFramesPerSecondWithTwoVideoWriters=round(replay_fps, 2),
    )
    (output / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for arg in ("binary", "parking", "lane", "output"):
        p.add_argument(arg, type=Path)
    args = p.parse_args()
    verify(*(v.resolve() for v in (args.binary, args.parking, args.lane, args.output)))
