"""Package real nuScenes driving captures, a Lexus and four calibrated cameras for Isaac Sim."""

import argparse
import json
import os
from pathlib import Path
import shutil
import tempfile
import zipfile

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdUtils, Vt

from project_paths import REPOSITORY_ROOT
from rigs.lexus import LEXUS_SOURCES, build_exporter, fetch_assets, install_cameras, view, write_lexus
from scenes.streetworld_capture import background, get_converter, metadata, sky_texture, tracked_vehicles

REPO = "https://huggingface.co/datasets/lvchangfu/streetworld-benchmark"
REVISION = "830f6f5066dae7b57a1ff89f32b3fbbd1821a76f"
BASE = REPO + "/resolve/" + REVISION + "/"
CLIPS = {
    "0009": "2e3b6f0a5a2f49c8fe87f34399433f3719dc9f1b5939fc2a8182cf0ed13d675f",
    "0061": "2699d83074a4420183cfc92fb1abc8eedcbc878cdf5d6c79c12c9bad4fea6c99",
}
LICENSE = "StreetWorld-LICENSE.txt"
CAR_LICENSE = "sample_vehicle_launch-LICENSE.txt"
FPS = 20


def capture_camera(stage, spec, poses, timestamps, origin):
    """Preserve the measured six-degree-of-freedom front view relative to our level car body."""
    camera = UsdGeom.Camera.Define(stage, "/World/Ego/RoadView")
    k = np.asarray(spec["K"])
    width, height = spec["W"], spec["H"]
    focal = 32. * k[0, 0] / width
    aperture_y = height * focal / k[1, 1]
    camera.CreateHorizontalApertureAttr(32.)
    camera.CreateVerticalApertureAttr(aperture_y)
    camera.CreateFocalLengthAttr(focal)
    camera.CreateHorizontalApertureOffsetAttr((width/2 - k[0, 2]) * 32. / width)
    camera.CreateVerticalApertureOffsetAttr((k[1, 2] - height/2) * aperture_y / height)
    # This camera sits at the original windshield. Clip the added Lexus cabin;
    # the four bumper/mirror fisheyes retain their own 5 cm near clipping planes.
    camera.CreateClippingRangeAttr(Gf.Vec2f(2.7, 4000.))
    optical = np.linalg.inv(np.asarray(spec["ego2camera"])) @ np.diag([1., -1., -1., 1.])
    transform = camera.AddTransformOp()
    for i, (pose, stamp) in enumerate(zip(poses, timestamps)):
        yaw = np.arctan2(pose[1, 0], pose[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        body = np.eye(4)
        body[:2, :2] = ((c, -s), (s, c))
        body[:3, 3] = pose[:3, 3] - origin + [1.35*c, 1.35*s, 0.]
        world = pose @ optical
        world[:3, 3] -= origin
        local = np.linalg.solve(body, world)
        value = Gf.Matrix4d(*local.T.ravel().tolist())
        transform.Set(value, float((stamp-timestamps[0]) * 1e-6 * FPS))
        if i == 0:
            transform.Set(value)


def author_drive(stage, poses, timestamps, origin):
    duration = (timestamps[-1] - timestamps[0]) / 1e6
    seconds = np.unique(np.append(np.arange(0., duration, 1/FPS), duration))
    samples = seconds * 1e6 + timestamps[0]
    measured = poses[:, :3, 3] - origin
    xyzh = np.column_stack([measured, np.unwrap(np.arctan2(poses[:, 1, 0], poses[:, 0, 0]))])
    x, y, z, yaw = [np.interp(samples, timestamps, channel) for channel in xyzh.T]
    distance = np.r_[0., np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    # nuScenes measures the original ego at the rear axle. Render our model from
    # its body centre, keeping the rear axle on the captured trajectory.
    centres = np.column_stack([x + 1.35*np.cos(yaw), y + 1.35*np.sin(yaw), z])
    start = np.maximum(0., seconds - .2)
    end = np.minimum(duration, seconds + .2)
    travel = np.interp(end, seconds, distance) - np.interp(start, seconds, distance)
    dyaw = np.interp(end, seconds, yaw) - np.interp(start, seconds, yaw)
    curvature = np.divide(dyaw, travel, out=np.zeros_like(travel), where=travel > .05)
    speed = travel / (end-start) * 3.6
    steering = np.degrees(np.arctan(2.79 * curvature))

    ego = UsdGeom.Xform.Define(stage, "/World/Ego")
    translate = ego.AddTranslateOp()
    rotate = ego.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
    translate.Set(Gf.Vec3d(*centres[0].tolist()))
    rotate.Set(float(np.degrees(yaw[0])))
    stage.DefinePrim("/World/Ego/Vehicle", "Xform").GetReferences().AddReference("./Lexus.usdc")
    for t, xyz, heading in zip(seconds * FPS, centres, np.degrees(yaw)):
        translate.Set(Gf.Vec3d(*xyz.tolist()), float(t))
        rotate.Set(float(heading), float(t))
    for key, values in (("station", distance), ("speedKmh", speed), ("steeringDeg", steering)):
        channel = ego.GetPrim().CreateAttribute("osv:"+key, Sdf.ValueTypeNames.Double)
        for t, value in zip(seconds * FPS, values):
            channel.Set(float(value), float(t))
    ego.GetPrim().CreateAttribute("osv:turn", Sdf.ValueTypeNames.Int).Set(0)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(duration * FPS)
    # The capture is appearance data. Supply a collision ribbon only along the measured drive.
    side = np.column_stack([-np.sin(yaw), np.cos(yaw), np.zeros_like(yaw)])
    points = np.stack([centres + 2.5*side, centres - 2.5*side], axis=1).reshape(-1, 3)
    mesh = UsdGeom.Mesh.Define(stage, "/World/RouteCollision")
    quad = 2 * np.arange(len(centres)-1)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(quad), 4, np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.stack([quad, quad+1, quad+3, quad+2], 1).ravel().astype(np.int32)))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    return float(distance[-1]), duration


def build(output, assets, clip, fetch, converter, exporter):
    name = clip + ".npz"
    fetch_assets(output, {name: (BASE+"nuscenes/"+name, CLIPS[clip]),
                          LICENSE: (BASE+"LICENSE", "0979b519220f5c73afa44aef2aca1eae438b984745a90fb63b9cb10a191932c7")}, fetch)
    fetch_assets(assets, LEXUS_SOURCES, fetch)
    with tempfile.TemporaryDirectory(dir=output) as tmp, np.load(output / name, allow_pickle=False) as archive:
        work = Path(tmp)
        info = metadata(archive, "scene")
        if archive["format_version"].item() != 1 or info["scene_name"] != clip or info["dataset"] != "nuscenes":
            raise ValueError("Unexpected StreetWorld capture or format")
        raw = metadata(archive, "ego_pose")
        times = np.array(sorted(int(k) for k in raw))
        poses = np.array([raw[str(k)] for k in times])
        origin = poses[0, :3, 3].copy()
        stem = "Singapore-" + clip
        root = work / (stem + ".usdc")
        stage = Usd.Stage.CreateNew(str(root))
        world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
        stage.SetDefaultPrim(world)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        stage.SetTimeCodesPerSecond(FPS)
        stage.SetFramesPerSecond(FPS)
        count = background(archive, converter, origin, work)
        print(f"{clip}: converted {count:,} captured street Gaussians", flush=True)
        stage.DefinePrim("/World/Street").GetReferences().AddReference("./Street.usdc")
        sky_texture(archive, work / "sky.jpg")
        write_lexus(assets, work)
        distance, duration = author_drive(stage, poses, times, origin)
        traffic = tracked_vehicles(archive, converter, stage, origin, work, times)
        install_cameras(stage, work, exporter)
        capture_camera(stage, metadata(archive, "camera")["FRONT"], poses, times, origin)
        view(stage, "/World/Ego/Chase", (-6.7, -.7, 2.8), (8., 0., .85), 4000.)
        fill = UsdLux.DomeLight.Define(stage, "/World/Lighting/Fill")
        fill.CreateIntensityAttr(450.)
        fill.CreateTextureFileAttr(Sdf.AssetPath("./sky.jpg"))
        fill.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
        fill.OrientToStageUpAxis()
        sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Sun")
        sun.CreateIntensityAttr(1300.)
        sun.CreateAngleAttr(3.)
        sun.AddRotateXYZOp().Set(Gf.Vec3f(35., -25., -40.))
        for src in (output/LICENSE, assets/CAR_LICENSE):
            shutil.copyfile(src, work/src.name)
        world.SetDocumentation("Real street and moving vehicles reconstructed by StreetWorld from nuScenes "
                               "(nuTonomy/Motional, CC BY-NC-SA 4.0 and nuScenes terms). Adapted to OpenUSD; "
                               "recorded ego route; non-rigid object models omitted. Added Autoware Lexus "
                               "(Apache-2.0), replacement cameras and a local route collider.")
        world.CreateAttribute("osv:dependencies", Sdf.ValueTypeNames.AssetArray).Set([
            Sdf.AssetPath("./"+item) for item in (LICENSE, CAR_LICENSE, "calibration.json", "surface.bin.z")])
        stats = dict(clip=clip, map=info["map_id"], streetGaussians=count, movingVehicles=traffic,
                     drivenMetres=round(distance, 2), durationSeconds=round(duration, 3))
        stage.GetRootLayer().customLayerData = {
            "cameraSettings": {"boundCamera": "/World/Ego/RoadView"},
            "renderSettings": {"rtx:rendermode": "RaytracedLighting",
                               "rtx:rtpt:gaussian:accumulatedAlbedo:enabled": True,
                               "rtx:rtpt:gaussian:accumulatedDepth:allHits:enabled": True,
                               "rtx:rtpt:gaussian:maxGaussiansToAccumulate": 128},
            "osvScenario": "streetworld", "osvSummary": json.dumps(stats),
            "sourceURL": REPO, "sourceRevision": REVISION}
        stage.GetRootLayer().Save()
        package = work / (stem + ".usdz")
        if not UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(root)), str(package)):
            raise RuntimeError("Could not package the captured drive")
        with zipfile.ZipFile(package) as z:
            required = {"Street.usdc", "Lexus.usdc", "lexus.jpg", "sky.jpg", LICENSE, CAR_LICENSE,
                        "calibration.json", "surface.bin.z"}
            if not required.issubset(z.namelist()) or z.testzip():
                raise RuntimeError("Incomplete driving scene package")
        package.replace(output / package.name)
        print(json.dumps(stats, indent=2), output / package.name, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=REPOSITORY_ROOT/"build/isaac-real-street")
    parser.add_argument("--vehicle-assets", type=Path, help="Cache for the Autoware mesh, texture and license")
    parser.add_argument("--clip", choices=CLIPS, default="0009")
    parser.add_argument("--download", action="store_true")
    parser.add_argument("--isaac", type=Path, default=Path(os.environ.get("ISAAC_SIM_ROOT", Path.home()/"isaacsim/6.2.0")))
    parser.add_argument("--exporter", type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    build(output, args.vehicle_assets or output/"assets", args.clip, args.download, get_converter(args.isaac),
          (args.exporter or build_exporter(output)).resolve())
