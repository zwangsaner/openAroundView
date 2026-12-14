"""Stream synchronized Isaac Sim RTX fisheyes to a local OpenSurroundView cockpit."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import struct
import sys
import time
import traceback
import uuid

from rigs.vehicle_profile import VehicleProfile
from scenes.corner_route import CornerRoute
from scenes.street_drive import RoadPath, StreetDrive
from rigs.street import EGO, FISHEYES, copy_rig, rendered_pose

A = (6.4, -12.0, -2.300519585609436)
B = (8.003430256469542, -6.218217280748262, -2.3044525384902954)
YAW = 74.5


def parse_options():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scene", type=Path)
    parser.add_argument("rig", type=Path, nargs="?", help="Donor rig for Tokyo Street and Urban Corner")
    parser.add_argument("stream", type=Path)
    parser.add_argument("--scenario", choices=("tokyo", "corner", "luxembourg", "streetworld", "scan", "city"), default="tokyo")
    parser.add_argument("--scale", type=int, choices=(1, 2), default=2)
    parser.add_argument("--aa", choices=("quality", "performance", "realtime", "native"), default="quality",
                        help="DLSS Quality, Performance, realtime (reduced RTX effects) or native-resolution DLAA")
    parser.add_argument("--fps", type=int, choices=(12, 30), default=30, help="Target simulation exposure rate")
    parser.add_argument("--startup-timeout", type=float, default=120, help="Maximum wait for first valid exposure")
    parser.add_argument("--vehicle-config", type=Path, help="Vehicle profile shared with the cockpit")
    parser.add_argument("--cuda-frames", action="store_true", help="Share NV12 with the local NVENC bridge")
    parser.add_argument("--sensor-calibration", type=Path, help="Render at the calibrated HIL sensor resolution")
    parser.add_argument("--record-nv12", type=Path, help="Write a fixed-step City Demo replay to a new directory")
    parser.add_argument("--frames", type=int, default=0, help="Stop after this many bundles (0 runs until closed)")
    parser.add_argument("--scene-start", type=float, default=0., help="Start time in the City Demo traffic scene (s)")
    parser.add_argument("--loop", action="store_true", help="Repeat City Demo from the beginning without reconnecting")
    parser.add_argument("--hide-ego", action="store_true",
                        help="Hide the City Demo vehicle and its shadow in the simulated fisheye images")
    args = parser.parse_args()
    if args.hide_ego and args.scenario != "city":
        parser.error("--hide-ego requires --scenario city")
    if args.loop and (args.scenario != "city" or args.record_nv12):
        parser.error("--loop is for live City Demo playback only")
    if (not math.isfinite(args.scene_start) or args.scene_start < 0
            or (args.scene_start and args.scenario != "city")):
        parser.error("--scene-start requires a nonnegative time and --scenario city")
    if args.record_nv12 and (not args.cuda_frames or args.frames <= 0 or args.scenario != "city"):
        parser.error("--record-nv12 requires --scenario city, --cuda-frames and positive --frames")
    if args.cuda_frames and not args.sensor_calibration:
        parser.error("--cuda-frames requires --sensor-calibration")
    if not math.isfinite(args.startup_timeout) or args.startup_timeout <= 0:
        parser.error("--startup-timeout must be positive")
    if args.scenario in ("tokyo", "corner") and args.rig is None:
        parser.error("This scenario requires a donor rig before the stream directory")
    return args


def startup_phase(stream, phase):
    pending = stream / "startup.next"
    pending.write_text(phase, encoding="ascii")
    pending.replace(stream / "startup")


def run(app, args):
    import numpy as np
    import carb
    import omni.timeline
    import omni.usd
    import omni.replicator.core as rep
    from isaacsim.core.rendering_manager import RenderingManager
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.sensors.experimental.rtx import CameraSensor
    from pxr import Gf, Usd, UsdGeom
    from scenes.street_proximity import StreetProximity

    # Fabric histories inherit their clock on creation. Set the exposure cadence
    # before opening the street or creating any of its four render products.
    RenderingManager.set_dt(1 / args.fps)
    packaged = args.scenario in ("luxembourg", "streetworld", "scan", "city")
    vehicle = VehicleProfile(args.vehicle_config)
    fixture = None if packaged else Usd.Stage.Open(str(args.rig.resolve()))
    if not packaged and not fixture:
        raise RuntimeError(f"Could not open donor rig {args.rig}")
    corner = args.scenario == "corner"
    if corner:
        route = CornerRoute(vehicle.rear_axle_to_center)
        drive = StreetDrive(route.half_trip)
        name, log = route.name, "CORNER"
        if not args.scene.is_file():
            from scenes.corner_scene import write_corner_scene

            write_corner_scene(args.scene, fixture, route)
        print("CORNER_STAGE", args.scene.resolve(), flush=True)
    elif args.scenario == "luxembourg":
        name, log = "卢森堡城区", "LUXEMBOURG"
    elif args.scenario == "streetworld":
        name, log = args.scene.stem, "STREETWORLD"
    elif args.scenario == "city":
        name, log = "NVIDIA City Demo Traffic", "CITY"
    elif args.scenario == "scan":
        name, log = args.scene.stem, "SCAN"
    else:
        length = math.hypot(B[0] - A[0], B[1] - A[1])
        route = RoadPath((0., length), (A, B), (math.radians(YAW),) * 2, (0., 0.))
        drive = StreetDrive()
        name, log = "Tokyo Street", "TOKYO"
    startup_phase(args.stream, "scene")
    ctx = omni.usd.get_context()
    city = args.scenario == "city"
    load = {"load_set": omni.usd.UsdContextInitialLoadSet.LOAD_NONE} if city else {}
    if not ctx.open_stage(str(args.scene.resolve()), **load):
        raise RuntimeError(f"Could not open street stage {args.scene}")
    stage = ctx.get_stage()
    if UsdGeom.GetStageUpAxis(stage) != "Z" or UsdGeom.GetStageMetersPerUnit(stage) != 1:
        raise RuntimeError("Expected a metre-scale Z-up street")
    if args.scenario in ("tokyo", "streetworld", "scan"):
        from isaacsim.replicator.nurec_utils.rendering_setup import setup_for_rendering

        ready, nurec, _, problems = setup_for_rendering(stage)
        if not ready or not nurec:
            raise RuntimeError(f"Expected a NuRec street: {problems}")
    settings = carb.settings.get_settings()
    if city:
        stage.Load("/World/City")
        settings.set_bool("/rtx/post/histogram/enabled", False)
        settings.set_bool("/rtx/post/motionblur/enabled", False)
    # The four products may need multiple Kit updates for a single simultaneous
    # exposure. Pace complete published bundles; allow those internal updates to run freely.
    settings.set_bool("/app/runLoops/main/rateLimitEnabled", False)
    settings.set_int("/rtx/post/aa/op", 4 if args.aa == "native" else 3)
    if args.aa != "native":
        settings.set_int("/rtx/post/dlss/execMode", 2 if args.aa == "quality" else 0)
        # The scanned street already contains its lighting. One direct-light sample
        # is sufficient for the sparse synthetic geometry around the sensor rig.
        settings.set_int("/rtx/directLighting/sampledLighting/samplesPerPixel", 1)
    if args.aa == "realtime":
        # Keep calibrated products and direct lighting. Limit the secondary rays
        # competing with the GPU video decoder and cockpit on a shared GPU.
        # One bounce shows only the environment on this city stage.
        settings.set_int("/rtx/rtpt/maxBounces", 2)
        settings.set_bool("/rtx/directLighting/sampledLighting/enabled", True)
    stage.SetEditTarget(stage.GetSessionLayer())
    yu7 = city and stage.GetRootLayer().customLayerData.get("osvEgoModel") == "xiaomi-yu7"
    if yu7 or args.hide_ego:
        # The cockpit draws its own vehicle. A second shell casts a moving
        # shadow into both the live cameras and the stored ground samples.
        # Sensors and traffic are siblings of this prim or outside the ego.
        shell = stage.GetPrimAtPath(EGO + "/Vehicle")
        if not shell or not shell.IsA(UsdGeom.Imageable):
            raise RuntimeError("City Demo is missing the ego vehicle mesh group")
        UsdGeom.Imageable(shell).MakeInvisible()
        print(f"{log}_HIDDEN_EGO", shell.GetPath(), shell.GetDisplayName(), flush=True)
    replay = None
    if packaged:
        from scenes.replay import CityTrafficReplay, SceneReplay, read_scene_asset

        replay = (CityTrafficReplay(stage, args.scene_start, loop=args.loop, wheels=None if yu7 else vehicle.juniper_wheels,
                                    radius=vehicle.wheel_radius) if city else SceneReplay(stage, args.scenario))
        if args.record_nv12 and args.scene_start + (args.frames - 1) / args.fps > replay.end / replay.tcps:
            raise ValueError("Requested capture would exceed the scene duration")
    settings.set_bool("/app/player/useFixedTimeStepping", True)
    stage.SetFramesPerSecond(args.fps)
    tcps = replay.tcps if replay else args.fps
    stage.SetTimeCodesPerSecond(tcps)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(tcps * 86400)
    SimulationManager.setup_simulation(dt=1 / args.fps)
    if not packaged:
        proximity = StreetProximity(stage, route.centres, vehicle)
        print(f"{log}_RANGE_MESH", proximity.count, "nearby triangles", flush=True)
        copy_rig(fixture, stage.GetSessionLayer())
    ego = UsdGeom.Xformable(stage.GetPrimAtPath(EGO))
    if corner:
        # The saved USD can be played by itself. Drive the live rig from the session layer.
        donor = UsdGeom.Xformable(fixture.GetPrimAtPath(EGO))
        ego.CreateXformOpOrderAttr().Set(donor.GetXformOpOrderAttr().Get() or [])
    calibration_file = read_scene_asset(args.scene, "calibration.json") if packaged else vehicle.calibration.read_bytes()
    calibration = json.loads(calibration_file)["cameras"]
    if args.sensor_calibration:
        calibration_file = args.sensor_calibration.read_bytes()
    sensors_config = json.loads(calibration_file)["cameras"]
    rig_id = hashlib.sha256(calibration_file).hexdigest()
    sensors, clocks, poses, offsets = [], [], [], []
    borrowed_rgb = []
    borrow = args.cuda_frames and args.aa == "realtime"
    for side in FISHEYES:
        expected = calibration[side]
        path = f"{EGO}/Sensors/CAM_FISHEYE_{side}"
        prim = stage.GetPrimAtPath(path)
        pose = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        axes = np.column_stack([tuple(pose.TransformDir(Gf.Vec3d(*v))) for v in ((1, 0, 0), (0, -1, 0), (0, 0, -1))])
        def lens(key):
            return prim.GetAttribute("omni:lensdistortion:opencvFisheye:" + key).Get()
        if (prim.GetAttribute("omni:lensdistortion:model").Get() != "opencvFisheye"
                or not np.allclose(expected["worldFromOptical"], axes, atol=1e-6)
                or not np.allclose(expected["cameraWorld"], pose.ExtractTranslation(), atol=1e-6)
                or list(lens("imageSize")) != expected["imageSize"]
                or not np.allclose(expected["intrinsics"], [lens(k) for k in ("fx", "fy", "cx", "cy")])
                or not np.allclose(expected["distortion"], [lens(f"k{i}") for i in range(1, 5)])):
            raise ValueError(f"{side} calibration differs from the cockpit sampling map")
        if args.sensor_calibration:
            # Configure native render products, never resize the captured pictures.
            target = sensors_config[side]
            for key in ("worldFromOptical", "cameraWorld", "distortion"):
                if not np.allclose(target[key], expected[key], atol=1e-6):
                    raise ValueError(f"{side} HIL rig differs from the simulated camera ({key})")
            w, h = target["imageSize"]
            if w % 2 or h % 2 or not (128 <= w <= 4096 and 128 <= h <= 4096):
                raise ValueError(f"Invalid HIL resolution {w}x{h}")
            prefix = "omni:lensdistortion:opencvFisheye:"
            prim.GetAttribute(prefix + "imageSize").Set(Gf.Vec2i(w, h))
            for key, value in zip(("fx", "fy", "cx", "cy"), target["intrinsics"], strict=True):
                prim.GetAttribute(prefix + key).Set(float(value))
        else:
            w, h = (args.scale * v for v in expected["imageSize"])
        prim.GetAttribute("omni:sensor:tickRate").Set(float(args.fps))
        sensor = CameraSensor(path, resolution=(h, w), annotators=None if borrow else ["rgb"])
        sensors.append(sensor)
        if borrow:
            # The NV12 kernel finishes reading these strided RGBA views before
            # the next Kit update can overwrite the render products.
            rgb = rep.AnnotatorRegistry.get_annotator("rgb", device="cuda", do_array_copy=False)
            rgb.attach([str(sensor.render_product.GetPath())])
            borrowed_rgb.append(rgb)
        clock = rep.AnnotatorRegistry.get_annotator("ReferenceTime")
        clock.attach([str(sensor.render_product.GetPath())])
        clocks.append(clock)
        params = rep.AnnotatorRegistry.get_annotator("CameraParams")
        params.attach([str(sensor.render_product.GetPath())])
        poses.append(params)
        offsets.append(expected["cameraWorld"])
    offsets = np.asarray(offsets)
    if not packaged:
        transform = ego.AddTransformOp(opSuffix="streetDrive")

    def move(fraction):
        centre, heading, _ = route.pose(fraction * route.length)
        matrix = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(heading)))
        matrix.SetTranslateOnly(Gf.Vec3d(*centre))
        transform.Set(matrix)

    if city:
        # Startup can take seconds. Start the live clock only after warmup.
        replay.seek(replay.elapsed, True)
    elif replay:
        replay.move(time.monotonic(), True)
    else:
        move(0)
    timeline = omni.timeline.get_timeline_interface()
    timeline.set_time_codes_per_second(tcps)
    timeline.set_target_framerate(args.fps)
    timeline.set_ticks_per_frame(1)
    timeline.set_play_every_frame(True)
    # RTX needs advancing ticks to initialize all four CameraParams. Hold the
    # ego at the requested start, then seek the whole scene before publishing.
    warming_city = city
    if warming_city:
        timeline.set_auto_update(True)
    timeline.play()
    session = uuid.uuid4().hex
    started = None
    previous_stamp = None
    first_pose_tick = last_pose_tick = None
    seq = rejected = ticks = 0
    published_at = next_tick = None
    active = True
    waiting_since = last_report = time.monotonic()
    waiting_for = "render products"
    def stop(*_):
        nonlocal active
        active = False
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, stop)
    stop_file = args.stream / "stop"
    park_file = args.stream / "park"
    ring = None
    recorder = None
    if args.cuda_frames:
        from hil_nv12 import Nv12Ring
    if args.record_nv12:
        from scenes.replay import Nv12Recorder

        recorder = Nv12Recorder(args.record_nv12, FISHEYES, args.fps, len(vehicle.sonar))
    startup_phase(args.stream, "sensors")
    print(f"{log}_WARMUP", session, w, h, args.aa, args.fps, "target Hz", flush=True)
    try:
        while active and not stop_file.exists() and app.is_running() and (not args.frames or seq < args.frames):
            if args.sensor_calibration and next_tick is not None:
                # Pace the next exposure, not delivery of a completed group. Skip
                # this wait on an internal update with no new sensor timestamp.
                delay = next_tick - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
            tick = time.monotonic()
            if tick - last_report > 8 and tick - waiting_since > 5:
                print(f"{log}_WAIT", waiting_for, "seconds", round(tick-waiting_since, 1), flush=True)
                last_report = tick
            if tick - waiting_since > (args.startup_timeout if seq == 0 else 90):
                raise RuntimeError(f"Timed out waiting for {waiting_for}")
            parked = park_file.exists()
            if not replay:
                move(drive.fraction(tick, parked or started is None))
            elif not warming_city:
                if recorder:
                    exposure = args.scene_start + seq / args.fps
                    replay.seek(exposure, False)
                elif city and started is None:
                    replay.seek(replay.elapsed, True)
                elif replay.move(tick, parked or started is None):
                    print(f"{log}_LOOP", "after_frame", seq, "scene_s", round(replay.elapsed, 3), flush=True)
            app.update()
            rendered = time.monotonic()
            if not active or stop_file.exists():
                break
            ticks += 1
            times = [clock.get_data() for clock in clocks]
            if any(not t or not t.get("referenceTimeDenominator") for t in times):
                waiting_for = "reference time"
                continue
            stamps = [(int(t["referenceTimeNumerator"]), int(t["referenceTimeDenominator"])) for t in times]
            if len(set(stamps)) != 1:
                rejected += 1
                waiting_for = f"common timestamp {stamps}"
                continue
            stamp = stamps[0][0] / stamps[0][1]
            if stamp <= 0 or (previous_stamp is not None and stamp <= previous_stamp):
                waiting_for = f"advancing timestamp {stamp}"
                continue
            cameras = [params.get_data() for params in poses]
            if any(not camera or "cameraViewTransform" not in camera for camera in cameras):
                waiting_for = "camera poses"
                continue
            # CameraParams belongs to this render product. Derive telemetry from the rendered
            # optical center so a queued RTX frame never inherits the next submitted ego pose.
            views = np.array([c["cameraViewTransform"] for c in cameras], dtype=float).reshape(4, 4, 4)
            if np.any(abs(np.linalg.det(views)) < 1e-7):
                waiting_for = f"initialized optical poses (t={stamp:.3f})"
                continue
            if warming_city:
                timeline.set_auto_update(False)
                warming_city = False
                if args.aa == "realtime":
                    # Stage settings can override launch values on the first Kit tick.
                    settings.set_int("/rtx/rtpt/maxBounces", 2)
                    settings.set_int("/rtx/rtpt/maxSpecularAndTransmissionBounces", 1)
                    settings.set_int("/rtx/rtpt/maxVolumeBounces", 0)
                    settings.set_bool("/rtx/rtpt/cached/enabled", False)
                    settings.set_bool("/rtx/rtpt/lightcache/cached/enabled", False)
                    settings.set_bool("/rtx/directLighting/sampledLighting/enabled", True)
                    settings.set_int("/rtx/post/dlss/execMode", 0)
                previous_stamp = stamp
                waiting_for = "first synchronized City Demo exposure"
                continue
            world, yaw, spread = rendered_pose(np.linalg.inv(views)[:, 3, :3], offsets)
            if spread > .005:
                rejected += 1
                waiting_for = f"common ego pose (spread {spread:.4f} m)"
                continue
            if replay:
                state = replay.telemetry(world, yaw)
                if state is None or (recorder and abs(state["sceneSeconds"] - exposure) > 1e-6):
                    waiting_for = "a matching recorded vehicle pose"
                    continue
                dist = state["metres"]
                if city:
                    # The matching pose can be an earlier submission. Integrate
                    # vehicle signals on its clock, independent of render jitter.
                    # Keep sourceUs on the original camera-ready clock for latency.
                    state = state.copy()
                    pose_tick = state.pop("poseTick")
                    if not recorder and pose_tick is not None and last_pose_tick is not None and pose_tick <= last_pose_tick:
                        waiting_for = "advancing matched exposure"
                        continue
            else:
                dist, path_error = route.project(world)
                _, expected_yaw, curvature = route.pose(dist)
                if path_error > .035 or abs(math.remainder(yaw - expected_yaw, math.tau)) > math.radians(1):
                    raise RuntimeError(f"Rendered pose off the {name} route: {world}, yaw={math.degrees(yaw):.2f}°")
            frames = []
            unlit = False
            for index, sensor in enumerate(sensors):
                if borrow:
                    data = borrowed_rgb[index].get_data(device="cuda")
                    if isinstance(data, dict):
                        data = data.get("data")
                    if data is None or not data.size:
                        break
                    if data.size != h * w * 4 or not getattr(getattr(data, "device", None), "is_cuda", False):
                        raise RuntimeError("Expected a calibrated CUDA RGBA camera buffer")
                    data = data.reshape((h, w, 4))[:, :, :3]
                else:
                    data, _ = sensor.get_data("rgb")
                if data is None:
                    break
                if tuple(data.shape) != (h, w, 3):
                    break
                if seq == 0:
                    pixels = data.numpy()
                    if np.ptp(pixels) < 16:
                        break
                    # Sky and fisheye borders alone pass a global range check.
                    # City Demo is a daytime scene. Require road texture as well.
                    if city and args.aa == "realtime":
                        road = pixels[h//3:3*h//4:8, w//4:3*w//4:8]
                        if np.ptp(road) < 8 or np.mean(road) < 5:
                            unlit = True
                            break
                frames.append(data if args.cuda_frames else np.ascontiguousarray(data.numpy()))
            if len(frames) != 4:
                waiting_for = "lit City Demo camera images" if unlit else f"four RGB images ({len(frames)} available)"
                continue
            last_capture = time.monotonic()
            if started is None:
                started = last_capture
                ticks = 1
            if published_at is not None and not args.sensor_calibration:
                delay = 1 / args.fps - (time.monotonic() - published_at)
                if delay > 0:
                    time.sleep(delay)
            now = time.monotonic()
            exposure_seconds = now - started
            if city and not recorder:
                last_pose_tick = tick if pose_tick is None else pose_tick
                if first_pose_tick is None:
                    first_pose_tick = last_pose_tick
                exposure_seconds = last_pose_tick - first_pose_tick
            if not replay:
                gear, speed = drive.motion(dist, route.length)
                turn = 2 if corner and gear == "D" and route.curve_start - 2.8 <= dist < route.curve_end + .4 else 0
                state = dict(metres=dist, routeLengthM=route.length, phase=route.phase(dist) if corner else "straight",
                             speedKmh=speed, gear=gear, steering=math.degrees(math.atan(vehicle.wheelbase * curvature)), turn=turn)
            waiting_since = now
            previous_stamp = stamp
            seq += 1
            meta = {
                "session": session, "seq": seq, "rig": rig_id, "width": w, "height": h,
                "sourceUs": int(last_capture * 1_000_000), "ref": stamps, "timeMs": time.time_ns() // 1_000_000,
                "xyz": world.tolist(), "poseSpreadM": spread, "yawDeg": math.degrees(yaw),
                "scene": name, "parked": parked, "time": exposure_seconds, "avmButton": False,
                "sonar": [-1] * len(vehicle.sonar) if packaged else proximity.ranges(world, yaw), "blind": [-1, -1], **state,
            }
            if args.cuda_frames:
                if ring is None:
                    ring = Nv12Ring(args.stream, w, h, frames[0].device)
                meta.update(ring.store(frames, seq))
                if recorder:
                    recorder.write(ring.slots[meta["gpuSlot"]][0].numpy(), meta)
            header = json.dumps(meta, separators=(",", ":")).encode()
            with (args.stream / "next.rgb").open("wb") as out:
                out.write(b"OSVLIVE1" + struct.pack("<I", len(header)) + header)
                if not args.cuda_frames:
                    for frame in frames:
                        out.write(memoryview(frame))
            os.replace(args.stream / "next.rgb", args.stream / "latest.rgb")
            if args.sensor_calibration:
                period = 1 / args.fps
                # Keep the 30 Hz phase through short Kit stalls. A long stall
                # resets the deadline instead of accumulating a catch-up backlog.
                next_tick = max(next_tick or tick, tick - (4 if borrow else 1) * period) + period
            published_at = time.monotonic()
            if seq == 1:
                (args.stream / "startup").unlink()
                print(f"{log}_LIVE_READY", session, w, h, args.aa, args.fps, "target Hz",
                      settings.get("/rtx/rendermode"), "AA", settings.get("/rtx/post/aa/op"),
                      "bounces", settings.get("/rtx/rtpt/maxBounces"), flush=True)
            if seq == 1 or seq % 60 == 0 or seq == args.frames:
                print(f"{log}_LIVE_FRAME", seq, stamps[0], round(dist, 3), "metres",
                      round((seq-1)/max(now-started, .001), 2), "Hz", "KitUpdates", ticks,
                      "mixedRejected", rejected, "tick_to_render_ms", round(1000 * (rendered - tick), 2),
                      "fetch_ms", round(1000 * (last_capture - rendered), 2),
                      "publish_ms", round(1000 * (published_at - last_capture), 2), flush=True)
    finally:
        if recorder:
            recorder.close()
        timeline.stop()
        for rgb in borrowed_rgb:
            rgb.detach()
        for params in poses:
            params.detach()
        for clock in clocks:
            clock.detach()
    print(f"{log}_LIVE_CLOSED", seq, flush=True)


if __name__ == "__main__":
    args = parse_options()
    args.stream = args.stream.resolve()
    args.stream.mkdir(parents=True, exist_ok=True)
    startup_phase(args.stream, "kit")
    from isaacsim import SimulationApp
    extra = ["--/app/telemetry/enabled=false", "--/app/extensions/registryEnabled=false",
             "--/app/asyncRendering=false", "--/app/settings/fabricDefaultSimPeriodNumerator=1",
             f"--/app/settings/fabricDefaultSimPeriodDenominator={args.fps}"]
    if args.scenario in ("tokyo", "streetworld", "scan"):
        extra.extend(["--enable", "isaacsim.replicator.nurec_utils", "--enable", "omni.rtx.spg"])
    if runtime := os.environ.get("OSV_ISAAC_RUNTIME"):
        extra += ["--portable-root", runtime]
    rendering = {"renderer": "RealTimePathTracing", "max_bounces": 2, "max_specular_transmission_bounces": 1,
                 "max_volume_bounces": 0} if args.aa == "realtime" else {}
    app = SimulationApp({**rendering, "headless": True, "active_gpu": 0, "multi_gpu": False,
                         "width": 640 * args.scale, "height": 480 * args.scale,
                         "anti_aliasing": 4 if args.aa == "native" else 3, "disable_viewport_updates": True,
                         "enable_crashreporter": False, "extra_args": extra})
    code = 0
    try:
        run(app, args)
    except Exception:
        traceback.print_exc()
        code = 1
    finally:
        app.close(exit_code=code)
    sys.exit(code)
