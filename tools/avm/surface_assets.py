import subprocess

import numpy as np
from PIL import Image

from .bowl_texture import Bowl


CAMERA_ORDER = ("FRONT", "RIGHT", "BACK", "LEFT")


def read_frames(capture, cameras):
    frames = {}
    for name, camera in cameras.items():
        file = capture / f"fisheye-{name.lower()}.png"
        with Image.open(file) as image:
            if image.width * camera["imageSize"][1] != image.height * camera["imageSize"][0]:
                raise ValueError(f"Frame aspect does not match the calibration: {file}")
            frames[name] = np.array(image.convert("RGB"))
    return frames


def export_bowl(exporter, calibration, profile, work, vehicle_config=None):
    file = work / f"{profile}.bin"
    command = [str(exporter), profile, str(file), str(calibration)]
    if vehicle_config is not None:
        command.append(str(vehicle_config))
    subprocess.run(command, check=True)
    return Bowl.read(file)
