"""Deployable profiles, cache preparation and ordered camera rings. No Python OpenCV dependency."""
import json
import math
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
TOOL = Path(sys.argv[1]).resolve()


def invoke(*args, fail=False, cache=""):
    result = subprocess.run([TOOL, *args], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                            env=dict(os.environ, OSV_PROJECTION_CACHE_DIR=str(cache), OPENBLAS_NUM_THREADS="1"))
    if result.returncode != (1 if fail else 0):
        raise RuntimeError(f"{args} returned {result.returncode}\n{result.stdout}\n{result.stderr}")
    return result.stdout


def lens(index, count):
    yaw = -2 * math.pi * index / count
    c, s = math.cos(yaw), math.sin(yaw)
    return {
        "imageSize": [160, 120], "intrinsics": [48.0, 48.0, 79.5, 59.5],
        "distortion": [0, 0, 0, 0], "cameraWorld": [1.5 * c, 0.75 * s, 0.8],
        "worldFromOptical": [[s, -0.6 * c, 0.8 * c], [-c, -0.6 * s, 0.8 * s], [0, -0.8, -0.6]]
    }


def run(folder):
    legacy = ROOT / "config/avm-vehicle.example.json"
    assert "grid=384x512 ppm=38" in invoke("--check", legacy)
    demo = ROOT / "config/vehicles/demo-grid/vehicle.json"
    assert "grid=320x400 ppm=32 sonar=4 cameras=4" in invoke("--check", demo, cache=folder)
    assert len(list(folder.glob("osv-ground-*.bin"))) == 2

    sample = ROOT / "demos/cockpit/captures/tokyo-street/position-A"
    captures = [sample / f"fisheye-{side}.jpg" for side in ("front", "right", "back", "left")]
    if all(f.is_file() for f in captures):
        # The bundled JPEGs have twice the calibrated width and height.
        assert "covered_pixels=" in invoke("--stitch", demo, folder / "demo.png", *captures)

    profile = json.loads(demo.read_text())
    path = folder / "vehicle.json"
    sensors = folder / "sensors.json"
    sensors.write_bytes((demo.parent / "sensors.json").read_bytes())
    rig = folder / "cameras.json"
    profile["files"]["calibration"] = rig.name
    path.write_text(json.dumps(profile))
    image = folder / "test.ppm"
    image.write_bytes(b"P6\n160 120\n255\n" + bytes((83, 135, 51)) * 160 * 120)
    output = folder / "bird.png"

    for count in (4, 6, 8):
        order = ["FRONT", "RIGHT", "BACK", "LEFT"] if count == 4 else [f"C{j}" for j in range(count)]
        cameras = {name: lens(i, count) for i, name in reversed(list(enumerate(order)))}
        data = {"cameraOrder": order, "cameras": cameras}
        rig.write_text(json.dumps(data))
        assert f"cameras={count} " + " ".join(order) in invoke("--check", path)
        info = invoke("--stitch", path, output, *([image] * count))
        assert int(info.split()[0].split("=")[1]) > 50000
        png = output.read_bytes()
        assert struct.unpack(">IIBB", png[16:26]) == (320, 400, 8, 6)
        invoke("--stitch", path, output, *([image] * (count - 1)), fail=True)
        rig.write_text(json.dumps(dict(data, cameraOrder=order[:-1] + order[:1])))
        invoke("--check", path, fail=True)
        rig.write_text(json.dumps({"cameras": cameras}))
        invoke("--check", path, fail=count != 4)
        rig.write_text(json.dumps(data))

    image.write_bytes(b"P6\n160 100\n255\n" + bytes((83, 135, 51)) * 160 * 100)
    invoke("--stitch", path, output, *([image] * count), fail=True)

    for change in ({"schemaVersion": 2}, {"grid": {"width": 309}}, {"ground": {"nearSideM": -1}},
                   {"vehicle": dict(profile["vehicle"], outlineM=[[1, 1], [-1, -1], [1, -1], [-1, 1]])},
                   {"parking": {"sonar": [{"side": "front", "xM": 1, "yM": 0, "yawDeg": 0}]}}):
        path.write_text(json.dumps(dict(profile, **change)))
        invoke("--check", path, fail=True)
    manifest = folder / "manifest.json"
    profile["files"]["manifest"] = manifest.name
    path.write_text(json.dumps(profile))
    invoke("--check", path, fail=True)
    manifest.write_text(invoke("--manifest", path))
    assert json.loads(manifest.read_text())["version"] == 1
    invoke("--check", path)
    for resource in (rig, sensors, path):
        original = resource.read_bytes()
        resource.write_bytes(original + b"\n")
        invoke("--check", path, fail=True)
        resource.write_bytes(original)
    invoke("--check", path)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp:
        run(Path(temp))
