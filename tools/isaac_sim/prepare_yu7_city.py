"""Repackage NVIDIA City Demo with the same calibrated YU7 mesh as the cockpit."""

import argparse
import json
from pathlib import Path
import struct
import tempfile
import zipfile

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

ROOT = Path(__file__).resolve().parents[2]
CREDITS = ROOT / "resources/cockpit/models/xiaomi-yu7/CREDITS.md"
OUTPUT = ROOT / "build/isaac-city-traffic/final/CityDemo-YU7-Traffic.usdz"


def write_vehicle(packed, target):
    # SceneHeader and the 12-float vertex layout in rendering/avm/Scene.h.
    # Reuse the fitted axles, normals, material roles and wheel groups verbatim.
    data = packed.read_bytes()
    header = struct.Struct("<14I16f3I2fI12f")
    h = header.unpack_from(data)
    if h[0] != 0x3356534f or not h[35] or h[13] % 3:
        raise ValueError("Expected an external-camera OSV3 scene")
    # OSV3 omits model names. Guard against relabelling another cockpit
    # vehicle with the credits of the current, pinned YU7 asset.
    if (h[12], h[13]) != (376_478, 1_754_286):
        raise ValueError("Repack with config/avm-city-yu7.json and the bundled YU7 mesh")
    offset = header.size + h[9] * 20 + h[11] * 4
    v = np.frombuffer(data, "<f4", h[12] * 12, offset).reshape(-1, 12)
    faces = np.frombuffer(data, "<u4", h[13], offset + v.nbytes).reshape(-1, 3)
    if set(v[:, 11]) != {-1, 0, 1, 2, 3} or not np.all(v[:, 9] < 0):
        raise ValueError("Expected the cockpit body and four named wheel groups")
    stage = Usd.Stage.CreateNew(str(target))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    root = UsdGeom.Xform.Define(stage, "/YU7").GetPrim()
    root.SetDisplayName("Xiaomi YU7")
    stage.SetDefaultPrim(root)
    roles = v[:, 10].astype(int)
    materials = {}
    # Material roles follow VehicleMesh.cpp. Use the dashboard's graphite finish.
    for role in np.unique(roles):
        color = v[roles == role, 6:9][0].tolist()
        if role == 1:
            color = [.038, .044, .059]
        path = f"/YU7/Looks/M{role}"
        mat = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.22 if role in (1, 2, 3) else .55)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(.65 if role in (1, 3, 4, 5) else .0)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        materials[role] = mat
    for part, name in enumerate(("Body", "FL", "FR", "RL", "RR"), -1):
        for role in materials:
            selected = faces[(v[faces[:, 0], 11] == part) & (roles[faces[:, 0]] == role)]
            if not selected.size:
                continue
            ids, local = np.unique(selected.flatten(), return_inverse=True)
            geom = UsdGeom.Mesh.Define(stage, f"/YU7/{name}/M{role}")
            geom.CreateSubdivisionSchemeAttr("none")
            p = np.ascontiguousarray(v[ids, :3])
            n = v[ids, 3:6].copy()
            n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-8)
            geom.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(p))
            geom.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.array([p.min(0), p.max(0)])))
            geom.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n))
            geom.SetNormalsInterpolation("vertex")
            geom.CreateFaceVertexCountsAttr(Vt.IntArray(len(selected), 3))
            geom.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(local.astype(np.int32)))
            UsdShade.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(materials[role])
    stage.GetRootLayer().Save()
    return len(faces)


def package(source, packed, target):
    if target.exists():
        raise FileExistsError(f"Choose a new output file: {target}")
    target.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(source) as src, tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        tmp = Path(tmp)
        layer = Sdf.Layer.CreateAnonymous(".usda")
        layer.ImportFromString(src.read(src.namelist()[0]).decode())
        if layer.customLayerData.get("osvScenario") != "nvidiaCityDemoTraffic":
            raise ValueError("Expected the original City Demo traffic stage")
        ego = layer.GetPrimAtPath("/World/Ego")
        # Delete all material overrides authored below the previous reference.
        del ego.nameChildren["Vehicle"]
        vehicle = Sdf.CreatePrimInLayer(layer, "/World/Ego/Vehicle")
        vehicle.specifier = Sdf.SpecifierDef
        vehicle.referenceList.prependedItems = [Sdf.Reference("./Xiaomi-YU7.usdc")]
        layer.customLayerData = dict(layer.customLayerData, osvEgoModel="xiaomi-yu7")
        files = layer.GetAttributeAtPath("/World.osv:files")
        files.default = Sdf.AssetPathArray([Sdf.AssetPath("./Xiaomi-YU7-CREDITS.md")
                                            if "ModelYJuniper" in asset.path else asset for asset in files.default])
        main = tmp / "CityDemo-YU7-Traffic.usda"
        layer.Export(str(main))
        car = tmp / "Xiaomi-YU7.usdc"
        triangles = write_vehicle(packed, car)
        route = json.loads(src.read("route.json"))
        route["vehicle"] = "2025 Xiaomi YU7"
        notes = src.read("SCENE-SOURCES.txt").decode().splitlines()
        notes = [line for line in notes if "ModelYJuniper" not in line]
        notes.append("2025 Xiaomi YU7 by Ddiaz Design, adapted for this rig. CC BY-NC-SA 4.0. See Xiaomi-YU7-CREDITS.md.")
        package_path = tmp / target.name
        with Sdf.ZipFileWriter.CreateNew(str(package_path)) as writer:
            def add(path, name):
                if not writer.AddFile(str(path), name):
                    raise RuntimeError(f"Failed to pack {name}")
            add(main, main.name)
            add(car, car.name)
            add(CREDITS, "Xiaomi-YU7-CREDITS.md")
            for entry in src.infolist()[1:]:
                name = entry.filename
                if "ModelYJuniper" in name or entry.is_dir():
                    continue
                payload = tmp / "payload"
                if name == "route.json":
                    payload.write_text(json.dumps(route, indent=2) + "\n")
                elif name == "SCENE-SOURCES.txt":
                    payload.write_text("\n".join(notes) + "\n")
                else:
                    payload.write_bytes(src.read(entry))
                add(payload, name)
        stage = Usd.Stage.Open(str(package_path), load=Usd.Stage.LoadNone)
        if not stage.GetPrimAtPath("/World/Ego/Vehicle/Body") or len(stage.GetPrimAtPath("/World/Ego/Sensors").GetChildren()) != 4:
            raise RuntimeError("Packaged vehicle or camera rig is incomplete")
        package_path.rename(target)
        print(f"{target} | Xiaomi YU7 | {triangles} triangles")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Original City Demo traffic USDZ")
    parser.add_argument("packed", type=Path, help="City Demo scene.bin generated by osv_pack_cockpit with xiaomi-yu7")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    package(args.source, args.packed, args.output)
