"""Run a prepared route in Isaac Sim RTX and capture validated camera frames."""

import argparse
from contextlib import contextmanager
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import traceback

from scenes.replay import read_scene_asset


DIRECTIONS = ("Front", "Right", "Back", "Left")
FISHEYES = {side: f"/World/Ego/Sensors/CAM_FISHEYE_{side.upper()}" for side in DIRECTIONS}
VIEWS = {**FISHEYES, "Chase": "/World/Ego/Chase", "RoadView": "/World/Ego/RoadView"}


class Capture:
    def __init__(self, app, stage, source, sync_animation=False):
        import numpy as np
        import omni.replicator.core as rep
        import omni.timeline
        from pxr import Sdf, Usd, UsdGeom, UsdRender

        self.app, self.stage = app, stage
        self.np, self.rep = np, rep
        self.Usd, self.UsdGeom, self.UsdRender = Usd, UsdGeom, UsdRender
        self.timeline = omni.timeline.get_timeline_interface()
        self.fps = stage.GetTimeCodesPerSecond()
        self.end = stage.GetEndTimeCode() / self.fps
        self.timeline.set_time_codes_per_second(self.fps)
        self.timeline.set_target_framerate(self.fps)
        self.timeline.set_play_every_frame(True)
        self.sync_animation = sync_animation
        if sync_animation:
            self.timeline.set_auto_update(False)
        self.source = Usd.Stage.Open(stage.GetRootLayer(), load=Usd.Stage.LoadNone)
        self.ego = self.source.GetPrimAtPath("/World/Ego")
        # Keep the renderer's timeline active while holding the ego at each requested exposure.
        # The stage on disk retains the animation for playback in Isaac Sim's viewport.
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            playback_ego = UsdGeom.Xformable(stage.GetPrimAtPath(self.ego.GetPath()))
            playback_ego.ClearXformOpOrder()
            self.move = playback_ego.AddTransformOp(opSuffix="rtxExposure")
        self.timeline.play()
        self.camera = None
        tiles = [tile for tile in source["tiles"] if stage.GetPrimAtPath(
            "/World/Photomesh/Tile_" + tile["id"].replace("-", "_"))]
        self.tile_paths = [Sdf.Path("/World/Photomesh/Tile_" + t["id"].replace("-", "_")) for t in tiles]
        self.bounds = np.asarray([t["bounds"] for t in tiles]).reshape(-1, 2, 2) - source["origin"]
        self.loaded = set()

    def prepare_tiles(self, xy):
        distance = self.np.linalg.norm(self.np.maximum(0, self.np.maximum(self.bounds[:, 0] - xy,
                                                                        xy - self.bounds[:, 1])), axis=1)
        load = {path for path, metres in zip(self.tile_paths, distance) if metres < 265.} - self.loaded
        unload = {path for path, metres in zip(self.tile_paths, distance) if metres > 315.} & self.loaded
        if load or unload:
            self.stage.LoadAndUnload(load, unload)
            self.loaded.difference_update(unload)
            self.loaded.update(load)
            return True
        return False

    @contextmanager
    def product(self, name, size):
        product = self.rep.create.render_product(VIEWS[name], size, name="FlindersRTX")
        self.product_path = product.path
        self.rgb = self.rep.AnnotatorRegistry.get_annotator("rgb")
        self.params = self.rep.AnnotatorRegistry.get_annotator("CameraParams")
        for annotator in (self.rgb, self.params):
            annotator.attach([product.path])
        self.size = size
        self.switch(name)
        try:
            yield
        finally:
            for annotator in (self.params, self.rgb):
                annotator.detach()
            product.destroy()
            for _ in range(6):
                self.app.update()

    def switch(self, name):
        self.camera = self.source.GetPrimAtPath(VIEWS[name])
        if not self.camera.IsA(self.UsdGeom.Camera):
            raise ValueError(f"Missing camera {VIEWS[name]}")
        product = self.UsdRender.Product.Get(self.stage, self.product_path)
        product.GetCameraRel().SetTargets([self.camera.GetPath()])

    def frame(self, seconds, settle=1, attempts=14, detail=True):
        np = self.np
        time = self.Usd.TimeCode(seconds * self.fps)
        transforms = self.UsdGeom.XformCache(time)
        expected = np.asarray(transforms.GetLocalToWorldTransform(self.camera))
        ego_pose = transforms.GetLocalToWorldTransform(self.ego)
        world = ego_pose.ExtractTranslation()
        if self.sync_animation:
            self.timeline.set_current_time(seconds)
        if self.prepare_tiles(self.np.array(world)[:2]):
            settle = max(settle, 8)
        width, height = self.size
        with self.Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self.move.Set(ego_pose)
        pose_error = math.inf
        image_shape = None
        level = None
        for attempt in range(settle + attempts):
            self.app.update()
            if attempt + 1 < settle:
                continue
            data = self.params.get_data()
            if not data or "cameraViewTransform" not in data:
                continue
            view = np.asarray(data["cameraViewTransform"], dtype=float).reshape(4, 4)
            if abs(np.linalg.det(view)) < 1e-7:
                continue
            actual = np.linalg.inv(view)
            pose_error = float(np.linalg.norm(expected[3, :3] - actual[3, :3]))
            if pose_error > .035 or not np.allclose(expected[:3, :3], actual[:3, :3], atol=.003):
                continue
            image = np.asarray(self.rgb.get_data())[..., :3]
            image_shape = image.shape
            if image.shape != (height, width, 3):
                continue
            sampled = image[::32, ::32]
            level = float(sampled.mean())
            if level > .4 and (not detail or np.ptp(sampled) > 12):
                record = {"seconds": seconds, "metres": self.ego.GetAttribute("osv:station").Get(time),
                          "speedKmh": self.ego.GetAttribute("osv:speedKmh").Get(time),
                          "x": world[0], "y": world[1], "z": world[2], "rtxPoseErrorM": pose_error,
                          "meanRgb": level}
                if self.sync_animation:
                    actual_seconds = self.timeline.get_current_time()
                    if abs(actual_seconds - seconds) > 1e-5:
                        continue
                    record["timelineSeconds"] = actual_seconds
                return image, record
        raise RuntimeError(f"No matching RTX frame from {self.camera.GetPath()} at {seconds:.4f} s "
                           f"(last camera position error {pose_error:.5f} m; RGB {image_shape}; "
                           f"mean luminance {level}; camera parameters: {list(self.params.get_data())})")


def save_stills(cap, args, route):
    from PIL import Image, PngImagePlugin

    points = route["checkpoints"]
    if args.checkpoint:
        points = [row for row in points if row["id"] in args.checkpoint]
        if len(points) != len(set(args.checkpoint)):
            raise ValueError("Unknown checkpoint requested")
    probe = args.mode == "probe"
    names = tuple(VIEWS) if probe else DIRECTIONS
    size = (1280, 960) if probe else (args.width, args.width * 3 // 4)
    records = []
    with cap.product(names[0], size):
        for point in points:
            for index, name in enumerate(names):
                cap.switch(name)
                rgb, record = cap.frame(point["seconds"], 14 if index == 0 else 9, attempts=40)
                file = args.output / (f"{point['id']}-{name}.png" if probe else f"{point['id']}/{name}.png")
                file.parent.mkdir(parents=True, exist_ok=True)
                metadata = PngImagePlugin.PngInfo()
                metadata.add_text("Description", f"Isaac Sim RTX {name}, {record['metres']:.2f} m, "
                                  f"{record['seconds']:.5f} s, {route['road']}, {route['vehicle']}")
                pending = file.with_suffix(".png.partial")
                Image.fromarray(rgb).save(pending, format="PNG", pnginfo=metadata, compress_level=1)
                pending.replace(file)
                record.update(file=file.relative_to(args.output).as_posix(), width=size[0], height=size[1],
                              camera=name, bytes=file.stat().st_size)
                records.append(record)
                print("RTX_PNG", json.dumps(record), flush=True)
    (args.output / "still-frames.json").write_text(json.dumps(records, indent=2) + "\n")


def record_drive(cap, args, route):
    size = (args.video_width, args.video_width * 9 // 16)
    movie = args.output / f"{args.scene.stem}-Drive.mp4"
    pending = movie.with_suffix(".partial.mp4")
    # Controllers run the route at its authored speeds; the exported video plays faster.
    capture_hz, playback_hz = args.capture_hz, 24
    seconds = cap.np.linspace(0., cap.end, int(math.ceil(cap.end * capture_hz)) + 1)
    command = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
               "-s:v", f"{size[0]}x{size[1]}", "-r", str(playback_hz), "-i", "-", "-an",
               "-c:v", "libx264", "-threads", "4", "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
               str(pending)]
    telemetry = []
    with cap.product(args.video_camera, size), subprocess.Popen(command, stdin=subprocess.PIPE) as encoder:
        try:
            for index, t in enumerate(seconds):
                rgb, state = cap.frame(float(t), 20 if index == 0 else 1, attempts=40 if index == 0 else 14,
                                       detail=False)
                telemetry.append({"frame": index, **state})
                encoder.stdin.write(rgb.tobytes())
                if index % (capture_hz * 15) == 0 or index + 1 == len(seconds):
                    print("RTX_DRIVE", json.dumps(telemetry[-1]), flush=True)
        finally:
            encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError("ffmpeg failed to encode the drive")
    distance = [state["metres"] for state in telemetry]
    progress = cap.np.diff(distance)
    reversing = (progress < -1e-5).any() if route.get("trafficStops") else (progress <= 0).any()
    if distance[0] != 0 or abs(distance[-1] - route["sizeM"]) > .001 or reversing:
        raise RuntimeError("Ray-traced cameras did not follow the full route in order")
    with (args.output / "drive-frames.csv").open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=telemetry[0].keys())
        writer.writeheader()
        writer.writerows(telemetry)
    pending.replace(movie)
    report = {"frames": len(telemetry), "durationS": cap.end, "metres": distance[-1],
              "simSamplesPerSecond": (len(seconds) - 1) / cap.end, "videoFramesPerSecond": playback_hz,
              "width": size[0], "height": size[1], "camera": args.video_camera,
              "maxPoseErrorM": max(s["rtxPoseErrorM"] for s in telemetry),
              "file": movie.name}
    (args.output / "drive.json").write_text(json.dumps(report, indent=2) + "\n")
    print("RTX_COMPLETED", json.dumps(report), flush=True)


def run(app, args):
    import carb
    import omni.usd

    args.output.mkdir(parents=True, exist_ok=True)
    context = omni.usd.get_context()
    if not context.open_stage(str(args.scene.resolve()), load_set=omni.usd.UsdContextInitialLoadSet.LOAD_NONE):
        raise RuntimeError(f"Cannot open {args.scene}")
    stage = context.get_stage()
    scenario = stage.GetRootLayer().customLayerData.get("osvScenario")
    if scenario not in ("flindersStreet", "malagaPicasso", "carlaTown10HD", "nvidiaCityDemo", "nvidiaCityDemoTraffic"):
        raise ValueError("Expected a prepared driving scene")
    if scenario in ("nvidiaCityDemo", "nvidiaCityDemoTraffic"):
        stage.Load("/World/City")
    route = json.loads(read_scene_asset(args.scene, "route.json"))
    source = json.loads(read_scene_asset(args.scene, "route-source.json"))
    settings = carb.settings.get_settings()
    settings.set_int("/rtx/post/aa/op", 1)  # TAA at native resolution.
    settings.set_bool("/rtx/post/histogram/enabled", False)
    settings.set_bool("/rtx/post/motionblur/enabled", False)
    cap = Capture(app, stage, source, sync_animation=scenario == "nvidiaCityDemoTraffic")
    try:
        if args.mode in ("probe", "stills", "all"):
            save_stills(cap, args, route)
        if args.mode in ("drive", "all"):
            record_drive(cap, args, route)
    finally:
        cap.timeline.stop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mode", choices=("all", "probe", "drive", "stills"), default="all")
    parser.add_argument("--checkpoint", action="append")
    parser.add_argument("--width", type=int, default=2560)
    parser.add_argument("--capture-hz", type=int, default=8)
    parser.add_argument("--video-camera", choices=("Chase", "RoadView"), default="Chase")
    parser.add_argument("--video-width", type=int, default=1152)
    args = parser.parse_args()
    if args.width < 4 or args.width % 4 or args.capture_hz < 1:
        parser.error("Provide a positive capture rate and a width divisible by four")
    if args.video_width < 32 or args.video_width % 32:
        parser.error("The video width must be a positive multiple of 32")
    if args.mode == "probe" and not args.checkpoint:
        parser.error("A probe needs at least one --checkpoint")
    from isaacsim import SimulationApp

    extra = ["--/app/telemetry/enabled=false", "--/app/extensions/registryEnabled=false",
             "--/app/asyncRendering=false", "--/UJITSO/datastore/localDataStore/largeChunkDiskBudgetMB=12288"]
    if runtime := os.environ.get("OSV_ISAAC_RUNTIME"):
        extra += ["--portable-root", runtime]
    app = SimulationApp({"headless": True, "multi_gpu": False, "anti_aliasing": 1, "width": 1152, "height": 648,
                         "disable_viewport_updates": True, "enable_crashreporter": False, "extra_args": extra})
    code = 0
    try:
        run(app, args)
    except Exception:
        traceback.print_exc()
        code = 1
    finally:
        app.close(exit_code=code)
    sys.exit(code)
