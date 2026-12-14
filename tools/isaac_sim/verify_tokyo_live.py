"""Measure the four-camera output of a running Isaac Sim cockpit."""

import argparse
import hashlib
import json
from fractions import Fraction
from pathlib import Path
import struct
import time

import cv2
import numpy as np


def next_bundle(path, previous):
    try:
        stream = path.open("rb")
    except FileNotFoundError:
        return None
    with stream:
        header = stream.read(12)
        if len(header) != 12 or header[:8] != b"OSVLIVE1":
            raise ValueError("Invalid live bundle")
        length, = struct.unpack("<I", header[8:])
        if not 0 < length <= 4096:
            raise ValueError("Invalid metadata length")
        meta = json.loads(stream.read(length))
        if time.time() - meta["timeMs"] / 1000 > 2 or (meta["session"], meta["seq"]) == previous:
            return None
        frames = np.frombuffer(stream.read(), np.uint8).reshape(4, meta["height"], meta["width"], 3)
    return meta, frames


def correlation(reference, images, name):
    values = []
    for side, image in zip(("front", "right", "back", "left"), images):
        path = reference / ("position-" + name) / ("fisheye-" + side + ".png")
        anchor = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if anchor is None:
            raise ValueError(f"Missing reference image {path}")
        anchor = cv2.resize(anchor, image.shape[1::-1], interpolation=cv2.INTER_AREA)
        grey = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
        values.append(float(np.corrcoef(anchor[::6, ::6].ravel(), grey[::6, ::6].ravel())[0, 1]))
    return values


def check_corner(samples):
    forward = [meta for meta in samples if meta["gear"] == "D"]
    phases = {meta.get("phase") for meta in forward}
    if phases != {"approach", "turn", "exit"}:
        raise ValueError(f"Expected all three forward corner phases, observed {phases}")
    yaw_delta = forward[-1]["yawDeg"] - forward[0]["yawDeg"]
    steering = min(meta["steering"] for meta in forward)
    if abs(yaw_delta + 90) > 1 or steering > -20:
        raise ValueError(f"Expected a steered right turn, got heading change {yaw_delta}°, steering {steering}°")
    if any(meta["turn"] != 2 for meta in forward if meta["phase"] == "turn"):
        raise ValueError("Missing right indicator in the turn")
    if forward[0]["turn"] or forward[-1]["turn"]:
        raise ValueError("Right indicator did not transition on and off")
    return {"phases": ["approach", "turn", "exit"], "headingChangeDeg": yaw_delta, "peakSteeringDeg": steering}


def measure(directory, seconds, reference, parked=False, corner=False, startup_timeout=120):
    samples, seen = [], [set() for _ in range(4)]
    first = previous = last_stamp = None
    closest = {}
    maximum_skew = 0.0
    deadline = time.monotonic() + startup_timeout
    while time.monotonic() < deadline:
        if (directory / "stop").exists():
            raise RuntimeError("Isaac Sim stopped before the exposure check finished")
        bundle = next_bundle(directory / "latest.rgb", previous)
        if bundle is None:
            time.sleep(.008)
            continue
        meta, images = bundle
        now = time.monotonic()
        if parked and first is None and not (meta.get("parked") and meta["gear"] == "P"):
            previous = meta["session"], meta["seq"]
            time.sleep(.02)
            continue
        if first is None:
            first, deadline = now, now + seconds + 5
        elif meta["session"] != previous[0] or meta["seq"] <= previous[1]:
            raise RuntimeError("Source session or frame sequence changed during the measurement")
        previous = meta["session"], meta["seq"]
        stamps = [Fraction(n, d) for n, d in meta["ref"]]
        if len(stamps) != 4 or min(stamps) <= 0 or len(set(stamps)) != 1:
            raise ValueError(f"Four camera exposures differ: {stamps}")
        maximum_skew = max(maximum_skew, float(max(stamps) - min(stamps)))
        if last_stamp is not None and stamps[0] <= last_stamp:
            raise ValueError("Camera exposure time did not advance")
        last_stamp = stamps[0]
        for unique, image in zip(seen, images):
            unique.add(hashlib.blake2s(image[::11, ::11].tobytes(), digest_size=12).digest())
        if reference:
            for name, distance in (("A", 0), ("B", 6)):
                error = abs(meta["metres"] - distance)
                if name not in closest or error < closest[name][0]:
                    closest[name] = error, images
        samples.append(meta)
        if now - first >= seconds:
            break
    else:
        raise TimeoutError("Timed out waiting for an advancing four-camera stream")

    elapsed = (samples[-1]["timeMs"] - samples[0]["timeMs"]) / 1000
    if len(samples) < 2 or elapsed <= 0:
        raise ValueError("No advancing four-camera exposures")
    emitted = samples[-1]["seq"] - samples[0]["seq"] + 1
    distances = [m["metres"] for m in samples]
    if parked:
        if (any(not m.get("parked") or m["gear"] != "P" or m["speedKmh"] != 0 for m in samples)
                or np.ptp(distances) > .001):
            raise ValueError("Vehicle moved during the parked exposure check")
    elif min(map(len, seen)) < 2 or np.ptp(distances) < .001:
        raise ValueError("Expected a moving vehicle and changing images from each camera")
    result = {
        "session": samples[0]["session"], "samples": len(samples), "emitted": emitted,
        "driveState": "parked" if parked else "driving",
        "firstSeq": samples[0]["seq"], "lastSeq": samples[-1]["seq"],
        "size": [samples[0]["width"], samples[0]["height"]], "seconds": elapsed,
        "fps": (emitted - 1) / elapsed, "uniquePixelsPerCamera": [len(s) for s in seen],
        "maxTimeSkew": maximum_skew, "rangeM": [min(distances), max(distances)],
        "peakKmh": max(m["speedKmh"] for m in samples),
        "gears": sorted({m["gear"] for m in samples}),
        "cameraPoseSpreadMaxM": max(m["poseSpreadM"] for m in samples),
        "locations": [dict(point=k, offsetM=err, rawCorrelation=correlation(reference, imgs, k))
                      for k, (err, imgs) in closest.items()],
    }
    if corner:
        result["corner"] = check_corner(samples)
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path, help="Session directory printed by run_tokyo_cockpit.py")
    parser.add_argument("--seconds", type=float, default=19, help="Wall-clock sampling interval")
    parser.add_argument("--startup-timeout", type=float, default=120, help="Wait for the first bundle in seconds")
    parser.add_argument("--reference", type=Path, help="Optional capture directory with position-A and B")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--parked", action="store_true", help="Measure fresh exposures while the simulated vehicle is parked")
    mode.add_argument("--corner", action="store_true", help="Check the complete forward right turn from its start")
    parser.add_argument("--output", type=Path, help="Optional JSON report")
    args = parser.parse_args()
    if not all(np.isfinite(value) and value > 0 for value in (args.seconds, args.startup_timeout)):
        parser.error("Use positive durations")
    result = json.dumps(measure(args.directory, args.seconds, args.reference, args.parked, args.corner,
                                args.startup_timeout),
                        indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(result + "\n")
    print(result)
