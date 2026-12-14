"""Render full-resolution PNG stills from a driving USDZ using Isaac Sim RTX."""

import argparse
import json
import os
from pathlib import Path
import sys
import traceback

DEFAULT_VIEWS = ["VehicleDetail", "RoadView"]
FISHEYE_VIEWS = ["Front", "Right", "Back", "Left"]
VIEWS = {name: (f"/World/Ego/{name}", (3840, 2160)) for name in [*DEFAULT_VIEWS, "Chase"]}
VIEWS.update({side: (f"/World/Ego/Sensors/CAM_FISHEYE_{side.upper()}", (2560, 1920))
              for side in FISHEYE_VIEWS})


def capture(app, args):
    import carb
    import numpy as np
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.replicator.nurec_utils.rendering_setup import setup_for_rendering
    from PIL import Image, PngImagePlugin
    from pxr import Usd, UsdGeom, UsdLux, UsdRender

    context = omni.usd.get_context()
    if not context.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f"Could not open {args.scene}")
    stage = context.get_stage()
    success, is_scan, _, problems = setup_for_rendering(stage)
    if not success or not is_scan:
        raise RuntimeError(f"Expected a NuRec scene: {problems}")
    settings = carb.settings.get_settings()
    settings.set_int("/rtx/post/aa/op", 1)  # TAA at the requested resolution
    settings.set_bool("/rtx/post/motionblur/enabled", False)
    timeline = omni.timeline.get_timeline_interface()
    fps = stage.GetTimeCodesPerSecond()
    if not 0 <= args.seconds < stage.GetEndTimeCode() / fps:
        raise ValueError("Capture time must be inside the driving timeline")
    timeline.set_time_codes_per_second(fps)
    timeline.set_target_framerate(fps)
    timeline.set_play_every_frame(True)
    timeline.set_current_time(args.seconds)
    timeline.play()
    # Refresh the added emitters in the session layer. Reusing the state left
    # by the previous render product can overexpose meshes in NuRec composites.
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for prim in stage.Traverse():
            if prim.GetPath().HasPrefix("/World/Lighting") and prim.HasAPI(UsdLux.LightAPI):
                intensity = UsdLux.LightAPI(prim).GetIntensityAttr()
                intensity.Set(intensity.Get())
    args.output.mkdir(parents=True, exist_ok=True)
    names = args.view or DEFAULT_VIEWS + (FISHEYE_VIEWS if args.fisheyes else [])
    groups = {}
    for name in names:
        path, size = VIEWS[name]
        groups.setdefault(size, []).append((name, path))
    records = []
    try:
        for (width, height), views in groups.items():
            # Rebind one render product instead of keeping a new RTX buffer set
            # per view. The large original scan already consumes most of VRAM.
            product = rep.create.render_product(views[0][1], (width, height))
            rgb = rep.AnnotatorRegistry.get_annotator("rgb")
            rgb.attach([product.path])
            try:
                render_camera = UsdRender.Product.Get(stage, product.path).GetCameraRel()
                for name, path in views:
                    camera = UsdGeom.Camera.Get(stage, path)
                    if not camera:
                        raise RuntimeError(f"Missing camera {path}")
                    render_camera.SetTargets([camera.GetPath()])
                    for _ in range(args.samples):
                        timeline.set_current_time(args.seconds)
                        app.update()
                    image = np.asarray(rgb.get_data())[..., :3]
                    centre = image[height//4:-height//4, width//4:-width//4]
                    if image.shape != (height, width, 3) or np.ptp(image) < 25 or centre.mean() < 4:
                        raise RuntimeError(f"No full-resolution RGB output from {path}")
                    file = args.output / f"{args.scene.stem}-{name}.png"
                    metadata = PngImagePlugin.PngInfo()
                    metadata.add_text("Description", f"Isaac Sim RTX native {width}x{height} {path} at {args.seconds:g} s")
                    Image.fromarray(image).save(file, pnginfo=metadata, compress_level=3)
                    record = dict(file=file.name, camera=path, width=width, height=height, bytes=file.stat().st_size,
                                  seconds=args.seconds)
                    print("RTX_PNG", json.dumps(record), flush=True)
                    records.append(record)
            finally:
                rgb.detach()
                product.destroy()
                for _ in range(6):
                    app.update()
        report = args.output / (args.scene.stem + "-images.json")
        existing = {row["file"]: row for row in json.loads(report.read_text())} if report.is_file() else {}
        existing.update((row["file"], row) for row in records)
        report.write_text(json.dumps(list(existing.values()), indent=2) + "\n")
    finally:
        timeline.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, required=True)
    parser.add_argument("--samples", type=int, default=28, help="RTX updates at each camera pose")
    parser.add_argument("--fisheyes", action="store_true", help="Also render the four individual fisheyes")
    parser.add_argument("--view", choices=VIEWS, action="append", help="Choose specific cameras to render")
    args = parser.parse_args()
    if args.samples < 1:
        parser.error("--samples must be at least 1")
    from isaacsim import SimulationApp

    extra = ["--/app/telemetry/enabled=false", "--/app/extensions/registryEnabled=false",
             "--/app/asyncRendering=false", "--enable", "isaacsim.replicator.nurec_utils",
             "--enable", "omni.rtx.spg"]
    if runtime := os.environ.get("OSV_ISAAC_RUNTIME"):
        extra += ["--portable-root", runtime]
    app = SimulationApp({"headless": True, "multi_gpu": False, "anti_aliasing": 1, "width": 960, "height": 540,
                         "disable_viewport_updates": True, "enable_crashreporter": False, "extra_args": extra})
    code = 0
    try:
        capture(app, args)
    except Exception:
        traceback.print_exc()
        code = 1
    finally:
        app.close(exit_code=code)
    sys.exit(code)
