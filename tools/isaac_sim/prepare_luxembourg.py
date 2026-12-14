"""Build a portable Isaac Sim driving scene from LuST and Autoware's Lexus mesh."""

import argparse
import json
from pathlib import Path
import shutil
import sys
import tempfile
import zipfile

import sumolib
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdUtils

from project_paths import REPOSITORY_ROOT
from rigs.lexus import LEXUS_SOURCES, build_exporter, fetch_assets, install_cameras, view, write_lexus
from scenes.luxembourg_map import build_map
from scenes.luxembourg_traffic import HALF_SIZE, ORIGIN, TICKS_PER_SECOND, author_traffic, simulate

LUST = "https://raw.githubusercontent.com/lcodeca/LuSTScenario/5edb7ecb9ad196c39172b6eb95d19ed789f4b1a6/"
SOURCES = {
    **LEXUS_SOURCES,
    "lust.net.xml": (LUST + "scenario/lust.net.xml", "6f5d76223cf14b797ae6267f13b23eb6c872d76adec1fb22a8569a806dc09341"),
    "lust.poly.xml": (LUST + "scenario/lust.poly.xml", "abb519b3e12e0392111e9d0c3517e8f54ec424dedbb54dd9ceaf31a9eb3fcc8e"),
    "LuSTScenario-LICENSE.txt": (LUST + "LICENSE.md", "9a16c8681095f730e72ad6efe2b56c30a924552d4b6b6326868309749d64837b"),
}


def build(output, fetch, sumo, exporter):
    source = output / "assets"
    fetch_assets(source, SOURCES, fetch)
    net_file = source / "lust.net.xml"
    net = sumolib.net.readNet(str(net_file))
    with tempfile.TemporaryDirectory(dir=output) as tmp:
        work = Path(tmp)
        tracks, route_edges = simulate(net, net_file, work, sumo)
        root = work / "Luxembourg.usdc"
        stage = Usd.Stage.CreateNew(str(root))
        world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
        stage.SetDefaultPrim(world)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        UsdGeom.Xform.Define(stage, "/World/City")
        UsdGeom.Scope.Define(stage, "/World/Traffic")
        stats = build_map(stage, net, source / "lust.poly.xml")
        stats["lexusTriangles"] = write_lexus(source, work)
        author_traffic(stage, tracks)
        install_cameras(stage, work, exporter)
        sky = UsdLux.DomeLight.Define(stage, "/World/Lighting/Sky")
        sky.CreateIntensityAttr(650.)
        sky.CreateColorAttr(Gf.Vec3f(.82, .89, 1.))
        sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Sun")
        sun.CreateIntensityAttr(2100.)
        sun.CreateAngleAttr(1.3)
        sun.AddRotateXYZOp().Set(Gf.Vec3f(35., -30., -25.))
        view(stage, "/World/Ego/Chase", (-9., -3., 4.6), (2., 0., .65), 1000.)
        view(stage, "/World/Overview", (300., -1750., 2550.), (0., 0., 0.), 7500.)
        ego = stage.GetPrimAtPath("/World/Ego")
        distance = ego.GetAttribute("osv:station").Get(stage.GetEndTimeCode())
        stats.update(areaKm2=(2 * HALF_SIZE / 1000)**2, sumoOriginM=ORIGIN.tolist(),
                     routeEdges=route_edges, drivenMetres=round(distance, 2), vehicles=len(tracks),
                     durationSeconds=stage.GetEndTimeCode() / TICKS_PER_SECOND)
        world.SetDocumentation("Luxembourg SUMO Traffic (LuST), Codeca et al. (MIT), based on "
                               "© OpenStreetMap contributors (ODbL, https://www.openstreetmap.org/copyright). "
                               "Lexus mesh and texture from Autoware sample_vehicle_launch (Apache-2.0). "
                               "Buildings use source footprints and illustrative heights and facades.")
        credits = [name for name in SOURCES if name.endswith("LICENSE.txt")]
        for name in credits:
            shutil.copyfile(source / name, work / name)
        world.CreateAttribute("osv:sourceLicenses", Sdf.ValueTypeNames.AssetArray).Set(
            [Sdf.AssetPath("./" + name) for name in credits])
        world.CreateAttribute("osv:cockpitAssets", Sdf.ValueTypeNames.AssetArray).Set(
            [Sdf.AssetPath("./calibration.json"), Sdf.AssetPath("./surface.bin.z")])
        stage.GetRootLayer().customLayerData = {
            "cameraSettings": {"boundCamera": "/World/Ego/Chase"},
            "osvScenario": "luxembourg", "osvSummary": json.dumps(stats, sort_keys=True)}
        stage.GetRootLayer().Save()
        package = work / "Luxembourg.usdz"
        if not UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(root)), str(package)):
            raise RuntimeError("Could not package the driving scene")
        with zipfile.ZipFile(package) as archive:
            required = ["Lexus.usdc", "lexus.jpg", "calibration.json", "surface.bin.z", *credits]
            if archive.testzip() or not all(any(Path(p).name == f for p in archive.namelist()) for f in required):
                raise RuntimeError("USDZ has missing or corrupt dependencies")
        package.replace(output / package.name)
    print(json.dumps(stats, indent=2))
    print(output / "Luxembourg.usdz")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=REPOSITORY_ROOT / "build/isaac-luxembourg")
    parser.add_argument("--download", action="store_true", help="Fetch missing or changed upstream assets")
    parser.add_argument("--sumo", type=Path, default=shutil.which("sumo") or Path(sys.executable).with_name("sumo"))
    parser.add_argument("--exporter", type=Path, help="Path to the project's osv_export_bowl executable")
    args = parser.parse_args()
    output = args.output.resolve()
    exporter = args.exporter or build_exporter(output)
    build(output, args.download, args.sumo, exporter.resolve())
