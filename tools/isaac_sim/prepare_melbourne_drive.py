"""Author a Model Y drive down the captured Flinders Street corridor."""

import argparse
import json
from pathlib import Path
import shutil
import zipfile

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdUtils
from scipy.ndimage import gaussian_filter1d, median_filter
from scipy.spatial import cKDTree

from rigs.lexus import install_cameras, view
from scenes.melbourne_road_surface import repair_corridor
from scenes.melbourne_tiles import sample_path


FPS = 24
CITY_SOURCE = "https://data.melbourne.vic.gov.au/explore/dataset/city-of-melbourne-3d-textured-mesh-photomesh-2020/information/"
MOUNTS = {"FRONT": (2.452, 0., .64), "BACK": (-2.452, 0., .76),
          "RIGHT": (.82, -1.103, 1.188), "LEFT": (.82, 1.103, 1.188)}


def ground_intersections(triangles, samples):
    centres = triangles.mean(axis=1)
    radii = np.linalg.norm(triangles[:, :, :2] - centres[:, None, :2], axis=2).max(axis=1)
    results = np.full(len(samples), np.inf)
    # Each group has its own search radius, so the larger pavement triangles remain eligible.
    for lower, upper in zip((0., .6, 2., 6., 16.), (.6, 2., 6., 16., np.inf)):
        group = (radii > lower) & (radii <= upper)
        if not group.any():
            continue
        a, b, c = triangles[group].transpose(1, 0, 2)
        ab, ac = b - a, c - a
        area = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
        tree = cKDTree(centres[group, :2])
        for i, indices in enumerate(tree.query_ball_point(samples, float(radii[group].max()) + .001, workers=3)):
            if not indices:
                continue
            d = samples[i] - a[indices, :2]
            bx, by = ab[indices, :2].T
            cx, cy = ac[indices, :2].T
            s = (d[:, 0] * cy - d[:, 1] * cx) / area[indices]
            t = (bx * d[:, 1] - by * d[:, 0]) / area[indices]
            inside = (s >= -.0001) & (t >= -.0001) & (s + t <= 1.0001)
            heights = a[indices, 2] + s * ab[indices, 2] + t * ac[indices, 2]
            results[i] = min(results[i], heights[inside].min(initial=np.inf))
    results[~np.isfinite(results)] = np.nan
    return results


def build_route(source, ground, tiles):
    xy = sample_path(np.asarray(source["xy"]) - source["origin"], .80)
    xy = gaussian_filter1d(xy, 2.8, axis=0, mode="nearest")
    direction = np.gradient(xy, axis=0)
    direction /= np.linalg.norm(direction, axis=1, keepdims=True)
    left = direction[:, [1, 0]] * [-1, 1]
    xy += source.get("laneOffsetM", 1.30) * left
    stations = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    triangles = np.concatenate([np.load(ground / f"{tile['id']}.npy", allow_pickle=False)
                                for tile in tiles if tile.get("roadTriangles", 0)])
    tracks = xy[:, None, :] + left[:, None, :] * np.array([-.95, -.47, 0., .47, .95])[None, :, None]
    hits = ground_intersections(triangles, tracks.reshape(-1, 2)).reshape(len(xy), -1)
    measured = np.full(len(xy), np.nan)
    has_ground = np.any(np.isfinite(hits), axis=1)
    measured[has_ground] = np.nanmedian(hits[has_ground], axis=1)
    valid = np.flatnonzero(has_ground)
    missing_span = np.diff(stations[np.r_[0, valid, len(stations) - 1]]).max()
    if has_ground.mean() < .965 or missing_span > 12.:
        raise ValueError(f"Road surface coverage {has_ground.mean():.2%}; gap {missing_span:.2f} m")
    measured_z = np.interp(stations, stations[valid], measured[valid])
    # Overhead decks, trees and vehicles can hide the true street in aerial imagery.
    # Reject elevations that would require leaving the surrounding road at a steep grade.
    lower_surface = median_filter(measured_z, size=5, mode="nearest")
    delta = .11 * np.diff(stations)
    for i, step in enumerate(delta, 1):
        lower_surface[i] = min(lower_surface[i], lower_surface[i - 1] + step)
    for i in range(len(delta) - 1, -1, -1):
        lower_surface[i] = min(lower_surface[i], lower_surface[i + 1] + delta[i])
    road_inliers = np.flatnonzero(has_ground & (np.abs(measured - lower_surface) <= .45))
    if not len(road_inliers):
        raise ValueError("Could not recover an at-grade road surface")
    z = np.interp(stations, stations[road_inliers], measured[road_inliers])
    z = gaussian_filter1d(median_filter(z, size=5, mode="nearest"), 3.5, mode="nearest")
    positions = np.column_stack([xy, z + .024])
    heading = np.unwrap(np.arctan2(*np.gradient(xy, axis=0).T[::-1]))
    grade = np.clip(np.gradient(z, stations), -.12, .12)
    velocity = np.minimum(10.4, np.sqrt(3.2 * np.minimum(stations, stations[-1] - stations)))
    seconds = np.r_[0., np.cumsum(2 * np.diff(stations) / (velocity[1:] + velocity[:-1]))]
    interpolated = np.diff(stations[np.r_[0, road_inliers, len(stations) - 1]]).max()
    if interpolated > 42. or np.max(np.abs(np.gradient(z, stations))) > .16:
        raise ValueError(f"Could not recover a continuous street grade; largest bridged gap {interpolated:.2f} m")
    report = {"meshRoadHitFraction": float(has_ground.mean()), "maxMeshRoadSampleSpacingM": float(missing_span),
              "maxInterpolatedStreetSpanM": float(interpolated), "roadInlierFraction": len(road_inliers) / len(stations),
              "minRoadHeightAhdM": float(z.min()), "maxRoadHeightAhdM": float(z.max())}
    return stations, positions, heading, grade, velocity, seconds, report


def author_drive(stage, stations, positions, heading, grade, velocity, seconds):
    ego = UsdGeom.Xform.Define(stage, "/World/Ego")
    translate = ego.AddTranslateOp()
    yaw = ego.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
    pitch = ego.AddRotateYOp(UsdGeom.XformOp.PrecisionDouble)
    curvature = np.gradient(heading, stations)
    values = dict(station=stations, speedKmh=velocity * 3.6, steeringDeg=np.degrees(np.arctan(2.89 * curvature)))
    attrs = {name: ego.GetPrim().CreateAttribute("osv:" + name, Sdf.ValueTypeNames.Double) for name in values}
    for i, time in enumerate(seconds * FPS):
        wrapped = Usd.TimeCode(float(time))
        translate.Set(Gf.Vec3d(*positions[i]), wrapped)
        yaw.Set(float(np.degrees(heading[i])), wrapped)
        pitch.Set(float(-np.degrees(np.arctan(grade[i]))), wrapped)
        for name, attr in attrs.items():
            attr.Set(float(values[name][i]), wrapped)
    translate.Set(Gf.Vec3d(*positions[0]))
    yaw.Set(float(np.degrees(heading[0])))
    pitch.Set(float(-np.degrees(np.arctan(grade[0]))))
    ego.GetPrim().CreateAttribute("osv:turn", Sdf.ValueTypeNames.Int).Set(0)
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetFramesPerSecond(FPS)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(float(seconds[-1] * FPS))


def add_credits(root, output, vehicle):
    # Extract the small normalized vehicle USDZ so its authored relative assets remain unchanged.
    with zipfile.ZipFile(vehicle) as archive:
        for name in ("ModelYJuniper.usdc", "ModelYJuniper-CREDITS.md", "geometry/ModelYJuniper.usdc"):
            file = output / name
            file.parent.mkdir(parents=True, exist_ok=True)
            with archive.open(name) as source, file.open("wb") as sink:
                shutil.copyfileobj(source, sink)
    root.SetDocumentation(f"Flinders Street from the City of Melbourne 2020 aerial photomesh. {CITY_SOURCE}")
    (output / "SCENE-SOURCES.txt").write_text(
        f"City of Melbourne 3D Textured Mesh (Photomesh) 2020\n{CITY_SOURCE}\n"
        "Original OBJ tiles cropped, re-atlased and converted to USD. Source URLs and hashes in route-source.json.\n\n"
        "OpenStreetMap contributors, ODbL\nhttps://www.openstreetmap.org/copyright\n"
        "Route derived from Flinders Street OSM ways; see route-source.json.\n\n"
        "Model Y Juniper by BloxBloger, CC BY-NC 4.0. See ModelYJuniper-CREDITS.md.\n"
        "Mud Road (Pure Sky), Poly Haven, CC0\nhttps://polyhaven.com/a/mud_road_puresky\n"
        "Asphalt Track, Poly Haven, CC0, used to fill the hidden pavement under the survey mesh\n"
        "https://polyhaven.com/a/asphalt_track\n")
    root.CreateAttribute("osv:files", Sdf.ValueTypeNames.AssetArray).Set([
        Sdf.AssetPath("./" + name) for name in ("route-source.json", "route.json", "calibration.json",
                                               "surface.bin.z", "SCENE-SOURCES.txt")])


def set_exposure(camera):
    # Fixed exposure avoids the Kit fallback changing when a render product rebinds its camera.
    api = camera.GetMetadata("apiSchemas")
    inherited = api.GetAppliedItems() if api else []
    camera.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit(
        [*inherited, "OmniRtxCameraExposureAPI_1", "OmniRtxCameraAutoExposureAPI_1"]))
    for name, value in (("fStop", 5.), ("iso", 100.), ("time", .035), ("responsivity", .8821367)):
        camera.CreateAttribute(f"exposure:{name}", Sdf.ValueTypeNames.Float).Set(value)
    camera.CreateAttribute("omni:rtx:autoExposure:enabled", Sdf.ValueTypeNames.Bool).Set(False)


def build(args):
    args.output = args.output.resolve()
    source = json.loads(args.source.read_text())
    tiles = json.loads((args.ground / "tiles.json").read_text())
    stations, positions, heading, grade, velocity, seconds, report = build_route(source, args.ground, tiles)
    print("ROAD_PROFILE", report, flush=True)
    root = args.output / "FlindersStreet-ModelY.usda"
    stage = Usd.Stage.CreateNew(str(root))
    world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
    stage.SetDefaultPrim(world)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.Xform.Define(stage, "/World/Photomesh")
    repaired = repair_corridor(stage, args.output, tiles, positions, stations, args.asphalt)
    for tile in tiles:
        if tile["triangles"]:
            key = tile["id"]
            tile_prim = stage.DefinePrim("/World/Photomesh/Tile_" + key.replace("-", "_"))
            filename, tile["clearedTriangles"] = repaired[key]
            tile_prim.GetPayloads().AddPayload(f"./tiles/{filename}")
    author_drive(stage, stations, positions, heading, grade, velocity, seconds)
    add_credits(world, args.output, args.vehicle)
    stage.DefinePrim("/World/Ego/Vehicle").GetReferences().AddReference("./ModelYJuniper.usdc")
    install_cameras(stage, args.output, args.exporter.resolve(), MOUNTS)
    view(stage, "/World/Ego/Chase", (-7.1, -1.12, 3.0), (4.5, 0., 1.40), 400.)
    view(stage, "/World/Ego/RoadView", (2.56, 0., 1.52), (25., 0., 1.45), 450.)
    for side in MOUNTS:
        camera = UsdGeom.Camera.Get(stage, f"/World/Ego/Sensors/CAM_FISHEYE_{side}")
        camera.GetClippingRangeAttr().Set(Gf.Vec2f(.05, 350.))
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Ego")):
        if prim.IsA(UsdGeom.Camera):
            set_exposure(prim)
    sky = UsdLux.DomeLight.Define(stage, "/World/Lighting/Sky")
    if args.sky:
        shutil.copyfile(args.sky, args.output / "sky.hdr")
        sky.CreateTextureFileAttr(Sdf.AssetPath("./sky.hdr"))
        sky.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
        sky.AddOrientOp().Set(Gf.Quatf(.7071068, .7071068, 0, 0))
    sky.CreateIntensityAttr(520.)
    fill = UsdLux.DistantLight.Define(stage, "/World/Lighting/StreetFill")
    fill.CreateIntensityAttr(430.)
    fill.AddRotateXYZOp().Set(Gf.Vec3f(-12., 4., 0.))
    UsdLux.ShadowAPI.Apply(fill.GetPrim()).CreateShadowEnableAttr(False)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Sun")
    sun.CreateIntensityAttr(850.)
    sun.CreateAngleAttr(7.)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(36., -24., -30.))
    checkpoints = np.r_[np.arange(0., stations[-1], 125.), stations[-1]]
    report.update({"city": "Melbourne", "road": "Flinders Street", "vehicle": "Tesla Model Y Juniper",
                   "driveMode": "kinematic replay on the reconstructed road surface", "sizeM": float(stations[-1]),
                   "durationS": float(seconds[-1]), "cruiseKmh": float(velocity.max() * 3.6),
                   "tiles": tiles, "checkpoints": [{"id": f"{metres:04.0f}m", "metres": float(metres),
                    "seconds": float(time)} for metres, time in zip(checkpoints, np.interp(checkpoints, stations, seconds))],
                   "startWorldM": positions[0].tolist(), "endWorldM": positions[-1].tolist(), "timeCodesPerSecond": FPS})
    (args.output / "route.json").write_text(json.dumps(report, indent=2) + "\n")
    shutil.copyfile(args.source, args.output / "route-source.json")
    layer = stage.GetRootLayer()
    layer.customLayerData = {"cameraSettings": {"boundCamera": "/World/Ego/Chase"}, "osvScenario": "flindersStreet"}
    layer.Save()
    _, assets, unresolved = UsdUtils.ComputeAllDependencies(str(root))
    if unresolved:
        raise ValueError(f"Unresolved scene assets: {unresolved}")
    print(f"SCENE {root}: {stations[-1]:.2f} m, {seconds[-1]:.2f} s, {len(assets)} dependencies", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("--ground", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--vehicle", type=Path, required=True)
    parser.add_argument("--exporter", type=Path, required=True)
    parser.add_argument("--sky", type=Path)
    parser.add_argument("--asphalt", type=Path, required=True, help="Seamless pavement photograph for hidden road surfaces")
    build(parser.parse_args())
