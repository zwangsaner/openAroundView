"""Combine an original Niantic street scan, a metre-scale vehicle and a calibrated rig."""

import argparse
import json
from pathlib import Path
import shutil
import tempfile
import zipfile

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdUtils

from project_paths import REPOSITORY_ROOT
from rigs.lexus import build_exporter, file_hash, install_cameras, view

SCANS = {
    "bastille": ("bastille_place_nurec.usdz", "b746bf238bd6e69001c99d85eb5a37dccce9adb516eef163ade02be37f128fe5",
                 "Bastille-Highland", "Model3Highland", 4.720),
    "pondicherry": ("pondicherry_nurec.usdz", "852d0f8f50e82e39a9c2153f111a955a48bc45390f526cbb13896a6414839cb7",
                    "Pondicherry-Juniper", "ModelYJuniper", 4.794),
}
CAPTURE = "https://huggingface.co/datasets/NianticSpatial/real2sim-sample-usdz-scenes"
CAR_SOURCE = "https://github.com/aditano/tesla-studio/tree/0905e4274f197f47fbe22d562c8280bf3a420f40/public/models"
FPS = 24


def normalize_vehicle(source, output, model, length, credit):
    asset = Usd.Stage.Open(str(source))
    if not asset or not asset.GetDefaultPrim() or UsdGeom.GetStageUpAxis(asset) != "Y":
        raise ValueError("Expected a Y-up glTF conversion with a default prim")
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    extent = bounds.ComputeWorldBound(asset.GetDefaultPrim()).ComputeAlignedRange()
    # Highland was authored facing +X. Juniper faces -Z. The rig expects +X
    # forward, +Y left, +Z up and the body centre directly over the ground.
    axes = (((1, 0, 0), (0, 0, 1), (0, -1, 0)) if model == "Model3Highland"
            else ((0, -1, 0), (0, 0, 1), (-1, 0, 0)))
    corners = np.asarray([extent.GetCorner(i) for i in range(8)]) @ np.asarray(axes)
    low, high = corners.min(0), corners.max(0)
    scale = length / (high[0] - low[0])
    origin = (high + low) / 2
    origin[2] = low[2]
    transform = np.eye(4)
    transform[:3, :3] = np.asarray(axes) * scale
    transform[3, :3] = -origin * scale
    stage = Usd.Stage.CreateNew(str(output))
    root = UsdGeom.Xform.Define(stage, "/Vehicle")
    stage.SetDefaultPrim(root.GetPrim())
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    alignment = UsdGeom.Xform.Define(stage, "/Vehicle/Alignment")
    alignment.AddTransformOp().Set(Gf.Matrix4d(*transform.ravel().tolist()))
    body = stage.DefinePrim("/Vehicle/Alignment/Body")
    body.GetReferences().AddReference("./" + source.relative_to(output.parent).as_posix())
    imported = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    box = imported.ComputeWorldBound(root.GetPrim()).ComputeAlignedRange()
    if abs(box.GetMin()[2]) > .002 or not np.allclose(box.GetSize(), (high - low) * scale, atol=.002):
        raise ValueError("Imported vehicle alignment does not match its calibrated dimensions")
    root.GetPrim().SetDocumentation(f"{model}; converted from the credited glTF, aligned to metres. {CAR_SOURCE}")
    root.GetPrim().CreateAttribute("osv:credits", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("./" + credit.name))
    stage.GetRootLayer().Save()
    return (high - low) * scale


def road_height(stage, xy):
    """Intersect the scan's collision mesh with vertical rays at route samples."""
    prim = stage.GetPrimAtPath("/World/gauss/mesh")
    mesh = UsdGeom.Mesh(prim)
    matrix = np.asarray(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default()))
    vertices = np.asarray(mesh.GetPointsAttr().Get()) @ matrix[:3, :3] + matrix[3, :3]
    triangles = vertices[np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)]
    a, b, c = triangles.transpose(1, 0, 2)
    normals = np.cross(b - a, c - a)
    flat = (np.abs(normals[:, 2]) > .93 * np.linalg.norm(normals, axis=1)) & (triangles[:, :, 2].max(1) < -1.9)
    triangles = triangles[flat]
    lower, upper = triangles.min(1)[:, :2], triangles.max(1)[:, :2]
    heights = []
    for x, y in xy:
        nearby = (lower[:, 0] <= x) & (upper[:, 0] >= x) & (lower[:, 1] <= y) & (upper[:, 1] >= y)
        a, b, c = triangles[nearby].transpose(1, 0, 2)
        ab, ac, offset = b - a, c - a, (x, y) - a[:, :2]
        area = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
        s = (offset[:, 0] * ac[:, 1] - offset[:, 1] * ac[:, 0]) / area
        t = (ab[:, 0] * offset[:, 1] - ab[:, 1] * offset[:, 0]) / area
        inside = (s >= 0) & (t >= 0) & (s + t <= 1)
        heights.append(min((a[:, 2] + s * ab[:, 2] + t * ac[:, 2])[inside], default=np.nan))
    return np.asarray(heights)


def route(name, stage):
    if name == "bastille":
        # Smooth, low-speed loop on the paved interior of the plaza.
        radius, speed = 24.2, 3.0
        length = 2 * np.pi * radius
        stations = np.linspace(0., length, 388)
        angle = stations / radius - np.pi / 2
        xy = np.column_stack([.5 + radius*np.cos(angle), 2. + radius*np.sin(angle)])
    else:
        # Follow the centre of the narrow street between the two parking rows.
        speed = 1.7
        stations = np.linspace(0., 26., 89)
        direction = np.array([-.139, 1.])
        direction /= np.linalg.norm(direction)
        xy = [1.0, -10.5] + stations[:, None] * direction
    measured = road_height(stage, xy)
    valid = np.flatnonzero(np.isfinite(measured))
    if len(valid) < .55 * len(stations) or valid[0] > 4 or valid[-1] < len(stations) - 5:
        raise ValueError("Insufficient ground in the selected scan route")
    z = np.interp(stations, stations[valid], measured[valid])
    z = np.convolve(np.pad(z, 4, mode="edge"), np.ones(9)/9, mode="valid") + .015
    if name == "bastille":
        z[[0, -1]] = (z[0] + z[-1]) / 2
    return stations, np.column_stack([xy, z]), speed


def author_drive(stage, stations, positions, speed):
    t = stations * FPS / speed
    directions = np.gradient(positions[:, :2], axis=0)
    if np.linalg.norm(positions[0, :2] - positions[-1, :2]) < 1e-5:
        directions[[0, -1]] = (positions[1, :2] - positions[-2, :2]) / 2
    headings = np.unwrap(np.arctan2(directions[:, 1], directions[:, 0]))
    curvature = np.gradient(headings, stations)
    steering = np.degrees(np.arctan(2.875 * curvature))
    ego = UsdGeom.Xform.Define(stage, "/World/Ego")
    move, turn = ego.AddTranslateOp(), ego.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
    move.Set(Gf.Vec3d(*positions[0]))
    turn.Set(float(np.degrees(headings[0])))
    for time, xyz, yaw in zip(t, positions, np.degrees(headings)):
        move.Set(Gf.Vec3d(*xyz), float(time))
        turn.Set(float(yaw), float(time))
    for key, values in (("station", stations), ("steeringDeg", steering)):
        attr = ego.GetPrim().CreateAttribute("osv:"+key, Sdf.ValueTypeNames.Double)
        for time, val in zip(t, values):
            attr.Set(float(val), float(time))
    ego.GetPrim().CreateAttribute("osv:speedKmh", Sdf.ValueTypeNames.Double).Set(speed * 3.6)
    ego.GetPrim().CreateAttribute("osv:turn", Sdf.ValueTypeNames.Int).Set(0)
    UsdGeom.Scope.Define(stage, "/World/Traffic")
    stage.SetFramesPerSecond(FPS)
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(float(t[-1]))


def package(root, work, destination):
    # The NuRec file and both layers already resolve relative to the intended
    # archive layout. Package them in that layout without rewriting the scan.
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(str(root))
    if unresolved:
        raise RuntimeError(f"Unresolved assets in {root.name}: {unresolved}")
    dependencies = {Path(layer.realPath) for layer in layers} | {Path(asset) for asset in assets}
    partial = work / destination.name
    with Sdf.ZipFileWriter.CreateNew(str(partial)) as writer:
        for path in (root, *sorted(dependencies - {root})):
            if not writer.AddFile(str(path), path.relative_to(work).as_posix()):
                raise RuntimeError(f"Failed to package {path.name}")
    with zipfile.ZipFile(partial) as archive:
        if archive.testzip():
            raise RuntimeError(f"Corrupt package {root.name}")
    partial.replace(destination)


def build(name, scan_path, converted, car_credits, output, exporter):
    filename, checksum, title, model, length = SCANS[name]
    if file_hash(scan_path) != checksum:
        raise ValueError(f"Unexpected {filename} checksum")
    with tempfile.TemporaryDirectory(dir=output) as temp:
        work = Path(temp)
        with zipfile.ZipFile(scan_path) as source:
            for name_in_zip in ("default.usda", "gauss.usda", "mesh.usd", "sim.nurec"):
                with source.open(name_in_zip) as src, (work / name_in_zip).open("wb") as dest:
                    shutil.copyfileobj(src, dest)
        car_layer = work / (model + ".usdc")
        credit = work / (model + "-CREDITS.md")
        shutil.copyfile(car_credits, credit)
        shutil.copytree(converted.parent, work / "geometry")
        length, width, height = normalize_vehicle(work / "geometry" / converted.name, car_layer, model, length, credit)
        package(car_layer, work, output / (model + ".usdz"))
        stage = Usd.Stage.Open(str(work / "default.usda"))
        world = stage.GetDefaultPrim()
        stations, positions, speed = route(name, stage)
        author_drive(stage, stations, positions, speed)
        stage.DefinePrim("/World/Ego/Vehicle").GetReferences().AddReference("./" + car_layer.name)
        mounts = {"FRONT": (length/2 + .055, 0., .64), "BACK": (-length/2 - .055, 0., .76),
                  "RIGHT": (.82, -width/2 - .04, height*.72), "LEFT": (.82, width/2 + .04, height*.72)}
        install_cameras(stage, work, exporter, mounts)
        sunlight = name == "bastille"
        view(stage, "/World/Ego/RoadView", (length/2 + .09, 0., 1.42), (20., 0., .99), 500.)
        view(stage, "/World/Ego/Chase", (-6., -1.4 if sunlight else .45, 2.55), (3.5, 0., .88), 500.)
        view(stage, "/World/Ego/VehicleDetail", (5.3, -4.5 if sunlight else -1.4, 2.1), (.25, 0., .80), 500.)
        fill = UsdLux.DomeLight.Define(stage, "/World/Lighting/Ambient")
        fill.CreateIntensityAttr(550. if sunlight else 220.)
        fill.CreateColorAttr(Gf.Vec3f(.90, .96, 1.) if sunlight else Gf.Vec3f(1., .82, .6))
        key = UsdLux.DistantLight.Define(stage, "/World/Lighting/Key")
        key.CreateIntensityAttr(1250. if sunlight else 380.)
        key.CreateAngleAttr(30.)
        key.AddRotateXYZOp().Set(Gf.Vec3f(42., -21., -50.))
        stats = dict(scene=title, source=filename, vehicle=model, metres=round(float(stations[-1]), 2),
                     seconds=round(float(stations[-1]/speed), 2), capture=CAPTURE)
        layer = stage.GetRootLayer()
        layer.customLayerData = {**layer.customLayerData, "cameraSettings": {"boundCamera": "/World/Ego/RoadView"},
                                 "osvScenario": "scan", "osvSummary": json.dumps(stats)}
        (work / "Niantic-CREDITS.txt").write_text(
            f"Niantic Spatial Real2Sim scene {filename}, CC BY 4.0\n{CAPTURE}\n"
            "https://creativecommons.org/licenses/by/4.0/\n"
            "Changes: added car, cameras, illumination for the added car, and a route.\n")
        world.SetDocumentation(f"Niantic Spatial / CC BY 4.0. Added {model} and a prescribed test route. {CAPTURE}")
        world.CreateAttribute("osv:assets", Sdf.ValueTypeNames.AssetArray).Set(
            [Sdf.AssetPath("./"+f) for f in ("calibration.json", "surface.bin.z", "Niantic-CREDITS.txt")])
        layer.Save()
        result = output / (title + ".usdz")
        package(Path(layer.realPath), work, result)
        print(json.dumps(stats, indent=2), result, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", choices=SCANS)
    parser.add_argument("--output", type=Path, default=REPOSITORY_ROOT / "build/isaac-hd")
    parser.add_argument("--scan-file", type=Path, required=True)
    parser.add_argument("--converted-car", type=Path, required=True)
    parser.add_argument("--car-credits", type=Path, required=True)
    parser.add_argument("--exporter", type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    exporter = args.exporter or build_exporter(output)
    build(args.scan, args.scan_file.resolve(), args.converted_car.resolve(), args.car_credits.resolve(),
          output, exporter.resolve())
