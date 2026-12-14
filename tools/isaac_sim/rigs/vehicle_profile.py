"""Vehicle geometry shared by the live rig, motion model and proximity rays."""

import json

from project_paths import DEMO_CALIBRATION, REPOSITORY_ROOT


class VehicleProfile:
    def __init__(self, path=None):
        path = path or REPOSITORY_ROOT / "config/avm-vehicle.example.json"
        profile = json.loads(path.read_text(encoding="utf-8"))
        vehicle = profile["vehicle"]
        self.juniper_wheels = profile.get("simulation", {}).get("juniperWheels")
        self.wheel_radius = vehicle.get("wheelRadiusM", .34)
        self.wheelbase = vehicle["wheelbaseM"]
        half_length = (self.wheelbase + vehicle["frontOverhangM"] + vehicle["rearOverhangM"]) / 2
        self.rear_axle_to_center = half_length - vehicle["rearOverhangM"]
        half_width = vehicle["bodyWidthM"] / 2
        parking = profile.get("parking", {})
        self.max_range = parking.get("maxRangeM", 3.)
        self.sonar = [(s["xM"], s["yM"], s["yawDeg"]) for s in parking.get("sonar", [])]
        if not self.sonar:
            self.sonar = [(end * half_length, fraction * half_width, yaw)
                          for end, yaw in ((1, 0), (-1, 180)) for fraction in (.75, .25, -.25, -.75)]
        calibration = profile.get("files", {}).get("calibration")
        self.calibration = path.parent / calibration if calibration else DEMO_CALIBRATION
