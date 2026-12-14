"""Exercise board-owned capture, subscription and pairing without a hardware dependency."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile


def fixture(directory):
    cameras = {}
    for i, side in enumerate(("front", "right", "back", "left")):
        angle = -i * math.pi / 2
        x, y = math.cos(angle), math.sin(angle)
        cameras[side.upper()] = {
            "imageSize": [320, 180],
            "intrinsics": [100, 100, 159.5, 89.5],
            "distortion": [0, 0, 0, 0],
            "worldFromOptical": [[y, -0.6 * x, 0.8 * x], [-x, -0.6 * y, 0.8 * y], [0, -0.8, -0.6]],
            "cameraWorld": [2 * x, y, 0.8],
        }
        with (directory / (side + ".nv12")).open("wb") as stream:
            for n in range(6):
                stream.write(bytes([40 + 35 * i + 3 * n]) * (320 * 180))
                stream.write(bytes([128]) * (320 * 90))
    (directory / "calibration.json").write_text(json.dumps({"cameras": cameras}))
    (directory / "vehicle.csv").write_text(
        "time,gear,speed,steering,turn,avm,blindLeft,blindRight\n"
        "0,R,4,-8,0,0,-1,-1\n0.1,D,2,12,0,0,-1,-1\n"
    )


def main():
    with tempfile.TemporaryDirectory() as tmp:
        directory = Path(tmp)
        fixture(directory)
        with subprocess.Popen(
            [sys.argv[1], "--listen", "127.0.0.1:0", "--replay", tmp, "--repeat", "2",
             "--processing-width", "160", "--fps", "30"],
            stdout=subprocess.PIPE, text=True, env={**os.environ, "OSV_AVM_BACKEND": "cpu"},
        ) as service:
            try:
                ready = service.stdout.readline().strip()
                if not ready.startswith("Listening on "):
                    raise RuntimeError("Board capture service did not start")
                address = ready.split()[-1]
                subprocess.run([sys.argv[2], address, str(directory / "calibration.json")], check=True, timeout=22)
            finally:
                service.terminate()


if __name__ == "__main__":
    main()
