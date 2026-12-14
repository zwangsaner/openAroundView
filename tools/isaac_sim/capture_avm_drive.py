"""Capture synchronized RTX fisheyes, vehicle signals and independent pose truth from a passenger-car USD rig."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import traceback

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("rig", type=Path, nargs="?", help="existing USD with four mounted fisheyes")
parser.add_argument("output", type=Path)
parser.add_argument("--scenario", choices=("parking", "lane"), default="parking")
parser.add_argument("--fps", type=int, choices=(15, 30), default=15)
args = parser.parse_args()
output = args.output.resolve()
rig_path = args.rig.resolve() if args.rig else output / "fixture.usda"
output.mkdir(parents=True, exist_ok=False)
os.chdir(output)
from isaacsim import SimulationApp

app = SimulationApp(
    {
        "headless": True,
        "active_gpu": 0,
        "multi_gpu": False,
        "width": 640,
        "height": 480,
        "enable_crashreporter": False,
        "extra_args": [
            "--portable-root",
            tempfile.mkdtemp(prefix="osv-isaac-"),
            "--/app/telemetry/enabled=false",
            "--/app/extensions/registryEnabled=false",
        ],
    }
)

import numpy as np
import omni.timeline
import omni.usd
from isaacsim.sensors.experimental.rtx import CameraSensor
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux

NAMES = ("FRONT", "RIGHT", "BACK", "LEFT")
FPS = args.fps
WHEELBASE = 2.703


def calibration(prim):
    pose = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    axes = np.column_stack(
        [tuple(pose.TransformDir(Gf.Vec3d(*v))) for v in ((1, 0, 0), (0, -1, 0), (0, 0, -1))]
    )

    def field(key):
        return prim.GetAttribute("omni:lensdistortion:opencvFisheye:" + key).Get()

    return {
        "imageSize": list(field("imageSize")),
        "intrinsics": [field(k) for k in ("fx", "fy", "cx", "cy")],
        "distortion": [field("k" + str(i)) for i in range(1, 5)],
        "worldFromOptical": axes.tolist(),
        "cameraWorld": list(pose.ExtractTranslation()),
    }


def block(stage, name, xyz, size, rgb):
    block = UsdGeom.Cube.Define(stage, "/World/AvmTest/" + name)
    block.CreateSizeAttr(1)
    translate = block.AddTranslateOp()
    translate.Set(Gf.Vec3d(*xyz))
    block.AddScaleOp().Set(Gf.Vec3f(*size))
    block.CreateDisplayColorAttr([Gf.Vec3f(*rgb)])
    return translate


def create_fixture():
    stage = Usd.Stage.CreateNew(str(rig_path))
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    stage.SetTimeCodesPerSecond(60)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(6000)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.Xform.Define(stage, "/World/Ego")
    UsdGeom.Xform.Define(stage, "/World/Ego/Sensors")
    mounts = [
        (2.31, 0, 0.78, 0, -40),
        (0.75, -1.05, 1.12, -90, -45),
        (-2.31, 0, 0.83, 180, -40),
        (0.75, 1.05, 1.12, 90, -45),
    ]
    for name, (x, y, z, heading, tilt) in zip(NAMES, mounts):
        camera = UsdGeom.Camera.Define(stage, "/World/Ego/Sensors/CAM_FISHEYE_" + name)
        yaw, pitch = math.radians(heading), math.radians(tilt)
        forward = np.array(
            (math.cos(yaw) * math.cos(pitch), math.sin(yaw) * math.cos(pitch), math.sin(pitch))
        )
        right = np.array((math.sin(yaw), -math.cos(yaw), 0))
        rows = np.vstack((right, -np.cross(forward, right), -forward))
        camera.AddTranslateOp().Set(Gf.Vec3d(x, y, z))
        camera.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(
            Gf.Matrix3d(*rows.flatten().tolist()).ExtractRotation().GetQuat()
        )
        camera.CreateClippingRangeAttr(Gf.Vec2f(0.05, 100))
        camera.CreateHorizontalApertureAttr(20)
        camera.CreateVerticalApertureAttr(15)
        camera.CreateFocalLengthAttr(20 / math.pi)
        prim = camera.GetPrim()
        prim.AddAppliedSchema("OmniSensorAPI")
        prim.AddAppliedSchema("OmniLensDistortionOpenCvFisheyeAPI")
        prim.CreateAttribute("omni:lensdistortion:model", Sdf.ValueTypeNames.Token).Set("opencvFisheye")
        prefix = "omni:lensdistortion:opencvFisheye:"
        prim.CreateAttribute(prefix + "imageSize", Sdf.ValueTypeNames.Int2).Set(Gf.Vec2i(640, 480))
        for key, value in dict(
            fx=640 / math.pi, fy=640 / math.pi, cx=319.5, cy=239.5, k1=0, k2=0, k3=0, k4=0
        ).items():
            prim.CreateAttribute(prefix + key, Sdf.ValueTypeNames.Float).Set(value)
    block(stage, "Road", (0, 0, -0.15), (90, 60, 0.3), (0.08, 0.09, 0.10))
    for i, y in enumerate((-2.2, 2.2)):
        block(stage, f"Edge{i}", (0, y, 0.006), (84, 0.12, 0.012), (0.88, 0.88, 0.86))
    if args.scenario == "parking":
        for i, (x, y, color) in enumerate(
            [
                (10, 0, (0.65, 0.27, 0.08)),
                (2, -6, (0.12, 0.54, 0.26)),
                (-8, -3, (0.14, 0.36, 0.66)),
                (-9, 3, (0.77, 0.65, 0.12)),
                (3, 6, (0.29, 0.16, 0.58)),
            ]
        ):
            block(stage, f"Bollard{i}", (x, y, 0.70), (0.65, 0.65, 1.4), color)
    UsdLux.DomeLight.Define(stage, "/World/Sky").CreateIntensityAttr(240)
    sun = UsdLux.DistantLight.Define(stage, "/World/Sun")
    sun.CreateIntensityAttr(850)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(24, -36, -12))
    stage.GetRootLayer().Save()


def drive():
    if not args.rig:
        create_fixture()
    if not omni.usd.get_context().open_stage(str(rig_path)):
        raise RuntimeError("Cannot open rig")
    stage = omni.usd.get_context().get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    ego = UsdGeom.Xformable(stage.GetPrimAtPath("/World/Ego")).AddTransformOp(opSuffix="avmDrive")
    marker = (3.85, 0.32)
    block(stage, "GroundMarker", (*marker, 0.014), (0.8, 0.6, 0.025), (0.96, 0.005, 0.83))
    mover = block(stage, "MovingBlock", (4, -2, 0.24), (0.48, 0.45, 0.48), (0.02, 0.8, 0.03))
    rigs, sensors, encoders = {}, {}, {}
    timeline = omni.timeline.get_timeline_interface()
    rows = []
    try:
        for name in NAMES:
            path = f"/World/Ego/Sensors/CAM_FISHEYE_{name}"
            rigs[name] = calibration(stage.GetPrimAtPath(path))
            w, h = rigs[name]["imageSize"]
            sensors[name] = CameraSensor(path, resolution=(h, w), annotators=["rgb"])
            encoders[name] = subprocess.Popen(
                [
                    "ffmpeg",
                    "-loglevel",
                    "error",
                    "-f",
                    "rawvideo",
                    "-pixel_format",
                    "rgb24",
                    "-video_size",
                    f"{w}x{h}",
                    "-framerate",
                    str(FPS),
                    "-i",
                    "pipe:0",
                    "-an",
                    "-c:v",
                    "mjpeg",
                    "-threads",
                    "1",
                    "-q:v",
                    "2",
                    str(output / (name.lower() + ".avi")),
                ],
                stdin=subprocess.PIPE,
            )
        (output / "calibration.json").write_text(json.dumps({"cameras": rigs}, indent=2))
        timeline.set_play_every_frame(True)
        timeline.play()
        for _ in range(60):
            app.update()
        lane = args.scenario == "lane"
        x, y, yaw = (-16.0, -0.1, 0.06) if lane else (0.0, 0.0, 0.0)
        count = (34 if lane else 137) * FPS // 15
        for i in range(count):
            tick = i * 15 / FPS
            if lane:
                gear, speed, steer = "D", 54, 0
            elif tick < 16:
                gear, speed, steer = "P", 0, 0
            elif tick < 62:
                gear, speed, steer = "D", 7.2, 0
            elif tick < 81:
                gear, speed, steer = "D", 6, -15
            elif tick < 106:
                gear, speed, steer = "R", 5.4, 22
            elif tick < 120:
                gear, speed, steer = "R", 5.4, -22
            elif tick < 125:
                gear, speed, steer = "P", 0, 0
            else:
                gear, speed, steer = "D", 54, 0
            turn = 2 if not lane and 62 <= tick < 81 else 0
            ds = speed / 3.6 / FPS * (-1 if gear == "R" else 1)
            # Move the rear axle along a circular arc; report the resulting body-center pose.
            rear_x, rear_y = x - WHEELBASE / 2 * math.cos(yaw), y - WHEELBASE / 2 * math.sin(yaw)
            curvature = math.tan(math.radians(steer)) / WHEELBASE
            next_yaw = yaw + ds * curvature
            if abs(curvature) > 1e-7:
                rear_x += (math.sin(next_yaw) - math.sin(yaw)) / curvature
                rear_y += (math.cos(yaw) - math.cos(next_yaw)) / curvature
            else:
                rear_x += ds * math.cos(yaw)
                rear_y += ds * math.sin(yaw)
            yaw = next_yaw
            x, y = rear_x + WHEELBASE / 2 * math.cos(yaw), rear_y + WHEELBASE / 2 * math.sin(yaw)
            matrix = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)))
            matrix.SetTranslateOnly(Gf.Vec3d(x, y, 0))
            ego.Set(matrix)
            mover.Set(Gf.Vec3d(4, -2.6 + min(tick, 15) * 0.16, 0.24))
            for _ in range(6):
                app.update()
            for name, sensor in sensors.items():
                rgb, _ = sensor.get_data("rgb")
                if rgb is None:
                    raise RuntimeError(f"Missing {name} at frame {i}")
                raw = rgb.numpy()
                if (
                    raw.shape != (rigs[name]["imageSize"][1], rigs[name]["imageSize"][0], 3)
                    or np.ptp(raw) < 8
                ):
                    raise RuntimeError(f"Invalid {name} at frame {i}")
                encoders[name].stdin.write(raw.tobytes())
            sonar = [-1.0] * 8
            if 85 <= tick < 117:
                sonar[6] = max(0.26, 1.8 - (tick - 85) * 0.05)
            if 120 <= tick < 125:
                sonar[1] = 0.72
            rows.append(
                [
                    i / FPS,
                    gear,
                    speed,
                    steer,
                    turn,
                    int(tick == 124),
                    *sonar,
                    -1,
                    2.1 if turn else -1,
                    x,
                    y,
                    yaw,
                ]
            )
            if i % 25 == 0:
                print(f"Captured {i + 1}/{count} synchronized RTX sets", flush=True)
    finally:
        timeline.stop()
        for encoder in encoders.values():
            encoder.stdin.close()
        for encoder in encoders.values():
            if encoder.wait() != 0:
                raise RuntimeError("Video encoding failed")
    with (output / "vehicle.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "time",
                "gear",
                "speed",
                "steering",
                "turn",
                "avm",
                *[f"sonar{i}" for i in range(8)],
                "blindLeft",
                "blindRight",
            ]
        )
        writer.writerows(row[:-3] for row in rows)
    (output / "truth.json").write_text(
        json.dumps(
            {
                "fps": FPS,
                "scenario": args.scenario,
                "marker": marker,
                "leftLaneY": 2.2,
                "laneWidth": 0.12,
                "poses": [r[-3:] for r in rows],
            }
        )
    )
    print(f"Capture complete, {len(rows)} synchronized sets", flush=True)


try:
    drive()
except Exception:
    traceback.print_exc()
    app.close(exit_code=1)
else:
    app.close()
