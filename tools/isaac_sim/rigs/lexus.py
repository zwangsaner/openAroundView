"""Author the shared full-size Autoware Lexus, calibrated fisheyes and driver cameras."""

import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import urllib.request

import collada
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

from project_paths import DEMO_CALIBRATION, REPOSITORY_ROOT
LEXUS = "https://raw.githubusercontent.com/autowarefoundation/sample_vehicle_launch/93fb2600d3429059e428e0a54a97478080475b5d/"
LEXUS_SOURCES = {
    "lexus.dae": (LEXUS + "sample_vehicle_description/mesh/lexus.dae", "fccd51c2dc92a8215fbddc5006724f527484190065e6a0a43d0632ed15a458b4"),
    "lexus.jpg": (LEXUS + "sample_vehicle_description/mesh/lexus.jpg", "ae5addb7b0129661cea728ffd6547a0575724bc5b8e54cea3dfc7eceace22df4"),
    "sample_vehicle_launch-LICENSE.txt": (LEXUS + "LICENSE", "c71d239df91726fc519c6eb72d318ec65820627232b2f796219e87dcf35d0ab4"),
}


def file_hash(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def fetch_assets(directory, sources, download):
    directory.mkdir(exist_ok=True, parents=True)
    for name, (url, checksum) in sources.items():
        dest = directory / name
        if dest.is_file() and file_hash(dest) == checksum:
            continue
        if not download:
            raise ValueError(f"Missing or changed {dest}. Use --download to fetch the pinned assets.")
        with tempfile.TemporaryDirectory(dir=directory) as temp:
            incoming = Path(temp) / name
            with urllib.request.urlopen(url, timeout=90) as response, incoming.open("wb") as out:
                shutil.copyfileobj(response, out)
            if file_hash(incoming) != checksum:
                raise ValueError(f"Unexpected checksum for {url}")
            incoming.replace(dest)


def write_lexus(source, work):
    # Autoware's vehicle.xacro mounts this Y-up COLLADA mesh with Rx(90), Rz(180).
    model = collada.Collada(str(source / "lexus.dae"))
    prim, = next(model.scene.objects("geometry")).primitives()
    xyz = prim.vertex[:, [0, 2, 1]].copy()
    xyz[:, 0] *= -1
    xyz[:, :2] -= (xyz.min(0) + xyz.max(0))[:2] / 2
    xyz[:, 2] -= xyz[:, 2].min()
    stage = Usd.Stage.CreateNew(str(work / "Lexus.usdc"))
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Lexus").GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    mesh = UsdGeom.Mesh.Define(stage, "/Lexus/Body")
    indices = np.asarray(prim.vertex_index, dtype=np.int32)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(xyz))
    mesh.CreateExtentAttr([Gf.Vec3f(*p.tolist()) for p in (xyz.min(0), xyz.max(0))])
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(indices), 3, np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices.ravel()))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    # The source has separate UV indices and no authored vertex normals.
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                UsdGeom.Tokens.faceVarying)
    st.Set(Vt.Vec2fArray.FromNumpy(prim.texcoordset[0]))
    st.SetIndices(Vt.IntArray.FromNumpy(prim.texcoord_indexset[0].astype(np.int32).ravel()))
    mat = UsdShade.Material.Define(stage, "/Lexus/Paint")
    reader = UsdShade.Shader.Define(stage, "/Lexus/Paint/UV")
    reader.CreateIdAttr("UsdPrimvarReader_float2")
    reader.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    image = UsdShade.Shader.Define(stage, "/Lexus/Paint/Atlas")
    image.CreateIdAttr("UsdUVTexture")
    image.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("./lexus.jpg"))
    image.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    image.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
    surface = UsdShade.Shader.Define(stage, "/Lexus/Paint/Surface")
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(image.ConnectableAPI(), "rgb")
    surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.48)
    mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    stage.GetRootLayer().Save()
    shutil.copyfile(source / "lexus.jpg", work / "lexus.jpg")
    return len(indices)


def install_cameras(stage, work, exporter, mounts=None):
    calibration = json.loads(DEMO_CALIBRATION.read_bytes())
    cameras = calibration["cameras"]
    if mounts is None:
        # The Lexus mesh is 4.866 m long and 2.126 m wide including mirrors.
        cameras["FRONT"]["cameraWorld"][0] = 2.47
        cameras["BACK"]["cameraWorld"][0] = -2.47
        cameras["RIGHT"]["cameraWorld"][1] = -1.10
        cameras["LEFT"]["cameraWorld"][1] = 1.10
    else:
        for side, position in mounts.items():
            cameras[side]["cameraWorld"] = list(position)
    (work / "calibration.json").write_text(json.dumps(calibration, indent=2) + "\n")
    subprocess.run([sys.executable, str(REPOSITORY_ROOT / "tools/isaac_sim/prepare_cockpit_surface.py"),
                    str(work), str(exporter), str(work / "surface.bin.z"), "--ideal-lens"], check=True)
    for side, spec in cameras.items():
        camera = UsdGeom.Camera.Define(stage, "/World/Ego/Sensors/CAM_FISHEYE_" + side)
        basis = np.eye(4)
        basis[:3, :3] = np.diag([1, -1, -1]) @ np.asarray(spec["worldFromOptical"]).T
        basis[3, :3] = spec["cameraWorld"]
        camera.AddTransformOp().Set(Gf.Matrix4d(*basis.ravel().tolist()))
        camera.CreateClippingRangeAttr(Gf.Vec2f(.05, 150))
        camera.CreateHorizontalApertureAttr(20.)
        camera.CreateVerticalApertureAttr(15.)
        camera.CreateFocalLengthAttr(20 / np.pi)
        prim = camera.GetPrim()
        # Preserve the applied schemas even when authoring with stock OpenUSD.
        prim.SetMetadata("apiSchemas", Sdf.TokenListOp.CreateExplicit(
            ["OmniSensorAPI", "OmniLensDistortionOpenCvFisheyeAPI"]))
        prim.CreateAttribute("omni:lensdistortion:model", Sdf.ValueTypeNames.Token).Set("opencvFisheye")
        prefix = "omni:lensdistortion:opencvFisheye:"
        prim.CreateAttribute(prefix + "imageSize", Sdf.ValueTypeNames.Int2).Set(Gf.Vec2i(*spec["imageSize"]))
        for key, value in zip(("fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4"),
                              spec["intrinsics"] + spec["distortion"]):
            prim.CreateAttribute(prefix + key, Sdf.ValueTypeNames.Float).Set(value)


def view(stage, path, eye, target, far):
    camera = UsdGeom.Camera.Define(stage, path)
    camera.CreateHorizontalApertureAttr(32.)
    camera.CreateVerticalApertureAttr(18.)
    camera.CreateFocalLengthAttr(19.)
    camera.CreateClippingRangeAttr(Gf.Vec2f(.1, far))
    transform = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
    camera.AddTransformOp().Set(transform.GetInverse())


def build_exporter(output):
    build_dir = output / "bowl-build"
    subprocess.run(["cmake", "-S", str(REPOSITORY_ROOT), "-B", str(build_dir),
                    "-DOSV_BUILD_AVM=OFF", "-DOSV_BUILD_ISAAC_VALIDATION=ON", "-DBUILD_TESTING=OFF",
                    "-DCMAKE_BUILD_TYPE=Release"], check=True)
    subprocess.run(["cmake", "--build", str(build_dir), "--target", "osv_export_bowl"], check=True)
    return build_dir / "osv_export_bowl"
