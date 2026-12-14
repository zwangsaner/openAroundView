"""Start Isaac Sim and the Linux Flutter cockpit with a local or remote AVM service."""

import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time

from project_paths import DEMO_CALIBRATION, DEMO_SURFACE, REPOSITORY_ROOT

STARTUP_TIMEOUT = 120.0
NATIVE = REPOSITORY_ROOT / "build/osv-v2/src/runtime"
COCKPIT = REPOSITORY_ROOT / "cockpit/build/linux/x64/release/bundle/osv_cockpit"


def cockpit_environment(args, scene, address):
    env = dict(os.environ, OSV_SCENE=str(scene), OSV_BOARD_STREAM=address,
               OSV_VEHICLE_CONFIG=str(args.vehicle_config), OSV_VIDEO_DECODER=args.video_decoder)
    env.pop("OSV_REPLAY_DIR", None)
    if args.record_dir:
        env["OSV_RECORD_DIR"] = str(args.record_dir.resolve())
    return env


def stop_process(proc):
    if proc and proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def forward_service_log(output):
    # Keep draining the pipe after reading the two dynamically assigned ports.
    with output:
        for line in output:
            print(line, end="", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--isaac", type=Path, default=Path(os.environ.get("ISAAC_SIM_ROOT", Path.home() / "isaacsim/6.2.0")))
    parser.add_argument("--rig", type=Path, default=Path.home() / "isaacsim/scenes/passenger_car_sensors_fisheye.usda")
    parser.add_argument("--scenario", choices=("tokyo", "corner", "luxembourg", "streetworld", "scan", "city"),
                        default="tokyo", help="Select a driving scene")
    parser.add_argument("--scene", type=Path, help="Override the scene USD for the selected route")
    parser.add_argument("--cockpit", type=Path, default=COCKPIT)
    parser.add_argument("--native-dir", type=Path, default=NATIVE, help="Directory with osv_pack_cockpit and paint.filamat")
    parser.add_argument("--service", type=Path, default=REPOSITORY_ROOT / "build/hil/avm_service",
                        help="Local CPU service when --hil-host is omitted")
    hil = parser.add_argument_group("Hardware in the loop")
    hil.add_argument("--hil-host", help="IPv4 address of avm_service with --sensor-listen")
    hil.add_argument("--hil-maps", type=Path, help="Directory containing calibration.json and surface.bin.z")
    hil.add_argument("--sender", type=Path, default=REPOSITORY_ROOT / "build/hil/osv-isaac-hil")
    hil.add_argument("--board-port", type=int, default=7447)
    hil.add_argument("--sensor-port", type=int, default=7448)
    hil.add_argument("--uplink", choices=("nvenc", "nvenc-host", "nv12"),
                     help="NVENC with CUDA IPC, NVENC from host RGB, or packed raw NV12")
    hil.add_argument("--bitrate-kbps", type=int, default=6000, help="Uplink per camera")
    hil.add_argument("--video-decoder", choices=("auto", "nvdec", "cpu"), default="auto")
    hil.add_argument("--hil-frames", type=int, default=0, help="Stop after N transmitted groups, 0 runs interactively")
    parser.add_argument("--aa", choices=("quality", "performance", "realtime", "native"), default="quality",
                        help="DLSS Quality, Performance, realtime (reduced RTX effects) or native-resolution DLAA")
    parser.add_argument("--fps", type=int, choices=(12, 30), default=30, help="Target exposure rate for all four cameras")
    parser.add_argument("--startup-timeout", type=float, default=STARTUP_TIMEOUT, metavar="SECONDS",
                        help="Time to wait for the first synchronized bundle (default 120)")
    parser.add_argument("--record-dir", type=Path, help="Directory for touchscreen DVR recordings")
    parser.add_argument("--vehicle-config", type=Path,
                        help="Vehicle geometry, sonar and camera settings for the live rig and cockpit")
    parser.add_argument("--scene-start", type=float, default=0., help="Start time in the City Demo traffic scene (s)")
    parser.add_argument("--loop", action="store_true", help="Repeat City Demo from the beginning without reconnecting")
    parser.add_argument("--hide-ego", action="store_true", help="Hide the City Demo vehicle and its shadow in the fisheyes")
    args = parser.parse_args()
    if args.hide_ego and args.scenario != "city":
        parser.error("--hide-ego requires --scenario city")
    if args.loop and args.scenario != "city":
        parser.error("--loop requires --scenario city")
    if (not math.isfinite(args.scene_start) or args.scene_start < 0
            or (args.scene_start and args.scenario != "city")):
        parser.error("--scene-start requires a nonnegative time and --scenario city")
    if not math.isfinite(args.startup_timeout) or args.startup_timeout <= 0:
        parser.error("--startup-timeout must be positive")
    if args.vehicle_config is None:
        profile_name = "avm-city-yu7.json" if args.scenario == "city" else "avm-vehicle.example.json"
        args.vehicle_config = REPOSITORY_ROOT / "config" / profile_name
    args.vehicle_config = args.vehicle_config.resolve()
    args.native_dir = args.native_dir.resolve()
    args.uplink = args.uplink or ("nvenc" if args.hil_host else "nv12")
    if not args.hil_host and (args.uplink != "nv12" or args.video_decoder == "nvdec"):
        parser.error("The local CPU service accepts NV12 and returns JPEG")
    if (args.board_port == args.sensor_port or not 0 < args.sensor_port <= 65535 or
            not 0 < args.board_port <= 65535 or args.hil_frames < 0 or not 128 <= args.bitrate_kbps <= 50000):
        parser.error("Invalid HIL ports, frame limit or bitrate")

    scene = args.scene
    if scene is not None and not scene.is_file():
        parser.error(f"Missing {scene}")
    if scene is None:
        if args.scenario == "city":
            scene = REPOSITORY_ROOT / "build/isaac-city-traffic/final/CityDemo-YU7-Traffic.usdz"
            if not scene.is_file():
                parser.error("Build CityDemo-YU7-Traffic.usdz with prepare_yu7_city.py or provide --scene")
        elif args.scenario == "scan":
            scene = REPOSITORY_ROOT / "build/isaac-hd/Bastille-Highland.usdz"
            if not scene.is_file():
                parser.error("Build Bastille-Highland.usdz with prepare_scan_drive.py or pass --scene")
        elif args.scenario == "streetworld":
            scene = REPOSITORY_ROOT / "build/isaac-real-street/Singapore-0009.usdz"
            if not scene.is_file():
                parser.error("Build Singapore-0009.usdz with prepare_streetworld.py --download or pass --scene")
        elif args.scenario == "luxembourg":
            scene = REPOSITORY_ROOT / "build/isaac-luxembourg/Luxembourg.usdz"
            if not scene.is_file():
                parser.error("Build Luxembourg.usdz with prepare_luxembourg.py --download or pass --scene")
        elif args.scenario == "corner":
            scene = REPOSITORY_ROOT / "build/isaac-corner/UrbanCorner.usda"
        else:
            candidates = sorted((REPOSITORY_ROOT / "build").glob("*/scene/tokyo_street_nurec.usdz"))
            scene = next((path for path in candidates if path.is_file()), None)
            if scene is None:
                parser.error("Provide the Tokyo Street NuRec USDZ with --scene")
    isaac = args.isaac.resolve() / "python.sh"
    packaged = args.scenario in ("luxembourg", "streetworld", "scan", "city")
    rig = [] if packaged else [args.rig.resolve()]
    packer = args.native_dir / "osv_pack_cockpit"
    paint = args.native_dir / "paint.filamat"
    for path in (isaac, args.cockpit, args.vehicle_config, args.sender, packer, paint,
                 *rig, *([] if args.hil_host else [args.service])):
        if not path.is_file():
            parser.error(f"Missing {path}")

    stopped = False

    def request_stop(*_):
        nonlocal stopped
        stopped = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, request_stop)

    # Keep only live sensor buffers in shared memory. The packed scene is much larger.
    with tempfile.TemporaryDirectory(prefix=f"osv-{args.scenario}-", dir="/dev/shm") as directory, \
            tempfile.TemporaryDirectory(prefix="osv-scene-") as temporary:
        stream = Path(directory)
        work = Path(temporary)
        if args.hil_maps:
            calibration = args.hil_maps.resolve() / "calibration.json"
            surface = args.hil_maps.resolve() / "surface.bin.z"
        elif packaged:
            from scenes.replay import read_scene_asset

            calibration, surface = work / "calibration.json", work / "surface.bin.z"
            for asset in (calibration, surface):
                asset.write_bytes(read_scene_asset(scene, asset.name))
        else:
            calibration, surface = DEMO_CALIBRATION, DEMO_SURFACE
        for path in (calibration, surface):
            if not path.is_file():
                parser.error(f"Missing {path}")
        packed = work / "scene.bin"
        subprocess.run([packer, packed, paint, surface, calibration, args.vehicle_config],
                       cwd=REPOSITORY_ROOT, check=True)
        cuda = ["--cuda-frames"] if args.uplink == "nvenc" else []
        profile = ["--vehicle-config", str(args.vehicle_config)]
        label = {"corner": "Urban Corner", "tokyo": "Tokyo Street", "luxembourg": "Luxembourg"}.get(
            args.scenario, scene.stem)
        print(f"{label} live stream:", directory, flush=True)
        producer = subprocess.Popen(
            [str(isaac), "--no-ros-env", str(Path(__file__).with_name("tokyo_live.py").resolve()),
             str(scene.resolve()), *map(str, rig), directory,
             "--scenario", args.scenario, "--sensor-calibration", str(calibration), "--aa", args.aa, "--fps", str(args.fps),
             "--scene-start", str(args.scene_start), "--startup-timeout", str(args.startup_timeout), *cuda, *profile,
             *(["--loop"] if args.loop else []), *(["--hide-ego"] if args.hide_ego else [])],
            cwd=directory, start_new_session=True,
        )
        first_bundle = stream / "latest.rgb"
        deadline = time.monotonic() + args.startup_timeout
        cockpit = sender = service = None
        try:
            # Warm the four sensors before opening either network session.
            while not first_bundle.exists():
                if stopped:
                    return 0
                if producer.poll() is not None or time.monotonic() >= deadline:
                    print("Isaac Sim did not publish a synchronized group", file=sys.stderr)
                    return 1
                time.sleep(.05)

            if args.hil_host:
                sensors = f"{args.hil_host}:{args.sensor_port}"
                display = f"{args.hil_host}:{args.board_port}"
            else:
                # Use the same subscription as the board, on ephemeral loopback ports.
                service = subprocess.Popen(
                    [args.service, "--sensor-listen", "127.0.0.1:0", "--listen", "127.0.0.1:0",
                     "--calibration", calibration, "--fps", str(args.fps), "--software-codec", *profile],
                    stdout=subprocess.PIPE, text=True, env=dict(os.environ, OSV_AVM_BACKEND="cpu"))
                endpoints = []
                for prefix in ("Sensor input on ", "Listening on "):
                    line = service.stdout.readline().strip()
                    if not line.startswith(prefix + "127.0.0.1:"):
                        raise RuntimeError(f"Cannot start local AVM service: {line}")
                    endpoints.append(line.removeprefix(prefix))
                sensors, display = endpoints
                threading.Thread(target=forward_service_log, args=(service.stdout,), daemon=True).start()

            sender_command = [
                str(args.sender.resolve()), "--target", sensors, "--live-dir", directory,
                "--calibration", str(calibration), "--frames", str(args.hil_frames), "--fps", str(args.fps),
                "--uplink", "nv12" if args.uplink == "nv12" else "nvenc",
                "--bitrate-kbps", str(args.bitrate_kbps), *cuda, *profile,
            ]
            sender = subprocess.Popen(sender_command)
            retry_after = 0.
            backoff = .5
            sender_started = time.monotonic()
            cockpit = subprocess.Popen([args.cockpit.resolve()], env=cockpit_environment(args, packed, display))
            while not stopped and producer.poll() is None and cockpit.poll() is None:
                if service and service.poll() is not None:
                    return service.returncode or 1
                if sender.poll() is not None:
                    if sender.returncode:
                        if args.hil_frames or not args.loop:
                            return sender.returncode
                        # A new process reopens the CUDA mappings and starts each
                        # encoder with an IDR. Keep Kit and the reconnecting UI alive.
                        now = time.monotonic()
                        if not retry_after:
                            if now - sender_started >= 10.:
                                backoff = .5
                            retry_after = now + backoff
                            print(f"HIL sender exited ({sender.returncode}), retry in {backoff:g}s", flush=True)
                            backoff = min(5., backoff * 2)
                        if now >= retry_after:
                            sender = subprocess.Popen(sender_command)
                            sender_started = now
                            retry_after = 0.
                        time.sleep(.1)
                        continue
                    # The frame limit counts transmissions. Propagate any concurrent UI failure.
                    return cockpit.poll() or 0
                time.sleep(0.25)
            if args.hil_frames and not stopped:
                # The producer or cockpit exited before the requested groups were sent.
                return producer.returncode or cockpit.returncode or 1
            return producer.returncode or cockpit.returncode or 0
        finally:
            # Release all IPC mappings before the producer frees its CUDA allocations.
            stop_process(sender)
            (stream / "stop").touch()
            stop_process(cockpit)
            stop_process(service)
            if producer.poll() is None:
                try:
                    producer.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    try:
                        # python.sh can exit before its Kit child when signalled during rendering.
                        os.killpg(producer.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    producer.wait()


if __name__ == "__main__":
    sys.exit(main())
