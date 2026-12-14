"""Render the quadratic baseline and optimized bowl using the same cameras in Isaac Sim."""

import argparse
import json
import math
import os
from pathlib import Path


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture_root", type=Path)
    parser.add_argument("rig", type=Path, help="Original vehicle and lighting USD")
    parser.add_argument("sedan", type=Path, help="Meter-scale Y-up model USD with its nose along +Z")
    return parser.parse_args()


def add_vehicle(stage, model):
    UsdGeom.Imageable(stage.GetPrimAtPath("/World/Ego/Body")).MakeInvisible()
    vehicle = UsdGeom.Xform.Define(stage, "/World/PreviewVehicle")
    imported = stage.DefinePrim("/World/PreviewVehicle/Model")
    imported.GetReferences().AddReference(str(model.resolve()))
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
    box = bounds.ComputeWorldBound(imported).ComputeAlignedRange()
    size = box.GetSize()
    if box.IsEmpty() or size[2] <= size[0] or size[1] <= 0:
        raise ValueError(f"Expected a Y-up car with its length along Z, found bounds {box}")

    # Preserve proportions and fit the visual model into the existing rig's footprint.
    scale = min(4.65 / size[2], 2.08 / size[0])
    center = box.GetMidpoint()
    vehicle.AddTransformOp().Set(Gf.Matrix4d(
        0, scale, 0, 0,
        0, 0, scale, 0,
        scale, 0, 0, 0,
        -center[2] * scale, -center[0] * scale, -box.GetMin()[1] * scale, 1,
    ))
    print("SEDAN_SOURCE_BOUNDS", box, "DISPLAY_BOUNDS_METRES", (size[2] * scale, size[0] * scale, size[1] * scale),
          flush=True)


def material(stage, texture, path="/World/BowlMaterial"):
    surface = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, surface.GetPath().AppendChild("Surface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(1.0)
    emissive = shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f)

    if texture is None:
        reader = UsdShade.Shader.Define(stage, surface.GetPath().AppendChild("VertexColor"))
        reader.CreateIdAttr("UsdPrimvarReader_float3")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
        emissive.ConnectToSource(reader.CreateOutput("result", Sdf.ValueTypeNames.Float3))
    else:
        reader = UsdShade.Shader.Define(stage, surface.GetPath().AppendChild("BowlUV"))
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        sampler = UsdShade.Shader.Define(stage, surface.GetPath().AppendChild("BowlTexture"))
        sampler.CreateIdAttr("UsdUVTexture")
        sampler.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(texture.resolve())))
        sampler.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
        sampler.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        sampler.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("clamp")
        sampler.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
            reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        )
        emissive.ConnectToSource(sampler.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    surface.CreateSurfaceOutput().ConnectToSource(shader.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    return surface


def add_vehicle_mask(stage, inner_ring, colors):
    # The four cameras cannot see beneath the car. Use a neutral fill in the empty center.
    x, y = np.abs(inner_ring[:, :2]).max(axis=0)
    mesh = UsdGeom.Mesh.Define(stage, "/World/VehicleMask")
    mesh.CreatePointsAttr([Gf.Vec3f(a * float(x), b * float(y), 0) for a, b in
                           ((-1, -1), (1, -1), (1, 1), (-1, 1))])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    neutral = float(np.median(colors))
    mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.constant).Set([Gf.Vec3f(neutral)])
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material(stage, None, "/World/VehicleMaskMaterial"))


def author_bowl(stage, grid, faces, colors, texture):
    rings, columns, _ = grid.shape
    points = np.ascontiguousarray(grid.reshape(-1, 3), dtype=np.float32)
    mesh = UsdGeom.Mesh.Define(stage, BOWL)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.astype(np.int32).ravel()))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateExtentAttr([Gf.Vec3f(*map(float, points.min(axis=0))), Gf.Vec3f(*map(float, points.max(axis=0)))])
    if texture is None:
        mesh.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex).Set(Vt.Vec3fArray.FromNumpy(colors))
    else:
        with Image.open(texture) as image:
            height = image.height
        u = (faces % columns).astype(np.float32) / columns
        v = 1 - ((faces // columns) / (rings - 1) * (height - 1) + 0.5) / height
        wrap = np.ptp(u, axis=1) > 0.5
        u[wrap] += (u[wrap] < 0.5)
        uv = np.stack([u, v], axis=2).astype(np.float32).reshape(-1, 2)
        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying
        )
        st.Set(Vt.Vec2fArray.FromNumpy(uv))
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material(stage, texture))


def add_camera(stage, name, eye, up, aperture, orthographic=False):
    path = f"/World/AvmViews/{name}"
    view = UsdGeom.Camera.Define(stage, path)
    transform = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(0), Gf.Vec3d(*up)).GetInverse()
    view.AddTransformOp().Set(transform)
    view.CreateHorizontalApertureAttr(aperture[0])
    view.CreateVerticalApertureAttr(aperture[1])
    view.CreateClippingRangeAttr(Gf.Vec2f(0.1, 100))
    if orthographic:
        view.CreateProjectionAttr(UsdGeom.Tokens.orthographic)
    else:
        view.CreateFocalLengthAttr(aperture[1] / (2 * math.tan(math.radians(22.5))))
    return path


def preview_cameras(stage, vertices):
    aspect = WIDTH / HEIGHT
    x_extent, y_extent = np.abs(vertices[..., :2]).max(axis=(0, 1))
    half_height = 1.1 * max(float(x_extent), float(y_extent) / aspect)
    diag = 16 / math.sqrt(2)
    aperture = (15 * aspect, 15)
    return {
        "top": add_camera(stage, "Top", (0, 0, 20), (1, 0, 0),
                          (20 * half_height * aspect, 20 * half_height), orthographic=True),
        "orbit": add_camera(stage, "Orbit", (-diag, 0, diag), (1, 0, 1), aperture),
        "side": add_camera(stage, "Side", (0, -diag, diag), (0, 0, 1), aperture),
    }


def get_frames(app, cameras):
    # Wait for the RTX render products and material loading, then allow DLAA to settle.
    for tick in range(80):
        app.update()
        if tick < 12:
            continue
        frames = {}
        for name, camera in cameras.items():
            rgb, _ = camera.get_data("rgb")
            labels, info = camera.get_data("instance_id_segmentation")
            ids = [int(key) for key, value in info.get("idToLabels", {}).items()
                   if isinstance(value, str) and value.startswith(BOWL)]
            if rgb is None or labels is None or not ids:
                continue
            pixels = rgb.numpy().copy()
            y, x = np.nonzero(np.isin(labels.numpy().squeeze(), ids))
            if pixels.shape == (HEIGHT, WIDTH, 3) and np.ptp(pixels) > 0 and len(x) > 100:
                frames[name] = (pixels, [int(x.min()), int(y.min()), int(x.max()), int(y.max())])
        if len(frames) == len(cameras):
            return frames
    raise RuntimeError(f"Missing valid renders for {set(cameras) - set(frames)}")


def render_variant(app, args, capture, data, variant):
    context = omni.usd.get_context()
    if not context.open_stage(str(args.rig.resolve())):
        raise ValueError(f"Could not open {args.rig}")
    app.set_setting("/rtx/post/aa/op", 4)
    stage = context.get_stage()
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for path in ("/World/Road", "/World/LeftLine", "/World/RightLine", "/World/Targets"):
            prim = stage.GetPrimAtPath(path)
            if prim:
                UsdGeom.Imageable(prim).MakeInvisible()
        add_vehicle(stage, args.sedan)
        texture = capture / "bowl-atlas.png" if variant == "optimized" else None
        author_bowl(stage, data[variant], data["indices"], data["baseline_color"], texture)
        add_vehicle_mask(stage, data["baseline"][0], data["baseline_color"][:3 * data["baseline"].shape[1]])
        paths = preview_cameras(stage, data["baseline"])

    sensors = {name: CameraSensor(path, resolution=(HEIGHT, WIDTH), annotators=["rgb", "instance_id_segmentation"])
               for name, path in paths.items()}
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_play_every_frame(True)
    timeline.play()
    try:
        frames = get_frames(app, sensors)
    finally:
        timeline.stop()
    for name, (image, _) in frames.items():
        Image.fromarray(image).save(capture / f"{variant}-{name}.png")
    return {name: extent for name, (_, extent) in frames.items()}


if __name__ == "__main__":
    import traceback

    from isaacsim import SimulationApp

    args = arguments()
    WIDTH, HEIGHT = 1920, 1440
    BOWL = "/World/AvmBowl"
    extra = ["--/app/telemetry/enabled=false", "--/app/extensions/registryEnabled=false"]
    if runtime := os.environ.get("OSV_ISAAC_RUNTIME"):
        extra += ["--portable-root", runtime]
    app = SimulationApp({
        "headless": True, "active_gpu": 0, "multi_gpu": False, "width": WIDTH, "height": HEIGHT,
        "anti_aliasing": 4, "enable_crashreporter": False, "extra_args": extra,
    })
    try:
        import numpy as np
        import omni.timeline
        import omni.usd
        from isaacsim.sensors.experimental.rtx import CameraSensor
        from PIL import Image
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

        captures = sorted(args.capture_root.glob("position-*"))
        if not captures:
            raise ValueError(f"No capture positions in {args.capture_root}")
        for capture in captures:
            with np.load(capture / "bowl-render.npz") as mesh:
                extents = {
                    variant: render_variant(app, args, capture, mesh, variant)
                    for variant in ("baseline", "optimized")
                }
            (capture / "render-metrics.json").write_text(json.dumps(extents, indent=2) + "\n")
            print("RTX_COMPARISON_RENDERED", capture.name, extents, flush=True)
        print("ISAAC_COMPARISON_COMPLETE", flush=True)
    except Exception:
        traceback.print_exc()
        raise
    finally:
        app.close()
