"""Play time-sampled driving scenes and match vehicle telemetry to RTX exposures."""

from collections import deque
import math
import zipfile


def read_scene_asset(scene, name):
    if scene.suffix.lower() == ".usdz":
        with zipfile.ZipFile(scene) as package:
            return package.read(name)
    return scene.with_name(name).read_bytes()


class SceneReplay:
    def __init__(self, stage, scenario):
        from pxr import Gf, UsdGeom
        from rigs.street import EGO

        if stage.GetRootLayer().customLayerData.get("osvScenario") != scenario:
            raise ValueError(f"Expected a generated {scenario} scene")
        self.tcps = stage.GetTimeCodesPerSecond()
        self.end = stage.GetEndTimeCode()
        self.elapsed = 0.
        self.last = None
        self.hold = True
        self.history = deque(maxlen=128)
        ego = stage.GetPrimAtPath(EGO)
        self.actors = []
        self.phase = {"luxembourg": "traffic", "streetworld": "capture", "scan": "scan"}[scenario]
        for prim in [ego, *stage.GetPrimAtPath("/World/Traffic").GetChildren()]:
            actor = UsdGeom.Xformable(prim)
            source_position, source_yaw = actor.GetOrderedXformOps()
            actor.ClearXformOpOrder()
            target = actor.AddTransformOp(opSuffix="liveTraffic")
            target.Set(Gf.Matrix4d(1.))
            visibility = actor.GetVisibilityAttr()
            span = None
            if visibility.GetNumTimeSamples():
                times = source_position.GetTimeSamples()
                span = (times[0], times[-1])
            self.actors.append((source_position, source_yaw, target, visibility, span))
        self.channels = [ego.GetAttribute("osv:" + name) for name in ("station", "speedKmh", "steeringDeg", "turn")]
        self.length = self.channels[0].Get(self.end)

    def move(self, now, hold):
        from pxr import Gf, UsdGeom

        if self.last is not None and not self.hold:
            self.elapsed += now - self.last
        self.last, self.hold = now, hold
        tick = min(self.end, self.elapsed * self.tcps)
        for index, (source_position, source_yaw, target, visibility, span) in enumerate(self.actors):
            if span:
                visibility.Set(UsdGeom.Tokens.inherited if span[0] <= tick <= span[1] else UsdGeom.Tokens.invisible)
            position, yaw = source_position.Get(tick), source_yaw.Get(tick)
            transform = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw))
            target.Set(transform.SetTranslateOnly(position))
            if index == 0:
                station, speed, steering, turn = (attr.Get(tick) for attr in self.channels)
                parked = hold or tick >= self.end
                meta = dict(metres=station, routeLengthM=self.length, phase=self.phase, steering=steering,
                            gear="P" if parked else "D", speedKmh=0. if parked else speed, turn=turn)
                self.history.append((position, math.radians(yaw), meta))

    def telemetry(self, world, yaw):
        # RTX may still be delivering a previous submitted pose. Prefer the newest
        # matching one at a stop, when several submissions share the same pose.
        for position, heading, meta in reversed(self.history):
            if (math.dist(world, position) < .002
                    and abs(math.remainder(yaw - heading, math.tau)) < .0005):
                return meta
        return None


class JuniperWheels:
    """Pose the matching USD mesh parts in the session layer, without editing the packaged drive."""

    def __init__(self, stage, ego, groups, radius):
        from pxr import Gf, Usd, UsdGeom

        self.radius = radius
        self.previous = None
        self.groups = []
        vehicle = stage.GetPrimAtPath(ego + "/Vehicle")
        parts = {p.GetName(): p for p in Usd.PrimRange(vehicle) if p.IsA(UsdGeom.Mesh)}
        cache = UsdGeom.XformCache(Usd.TimeCode(0))
        for key in ("FL", "FR", "RL", "RR"):
            group = groups[key]
            hub = Gf.Vec3d(*group["hub"])
            ops = []
            basis = None
            for i in group["parts"]:
                prim = parts[f"Mesh{i}"]
                transform, _ = cache.ComputeRelativeTransform(prim, stage.GetPrimAtPath(ego))
                if basis is not None and transform != basis:
                    raise ValueError("Juniper wheel meshes have different local coordinate systems")
                basis = transform
                ops.append(UsdGeom.Xformable(prim).AddTransformOp(opSuffix="liveWheel"))
            # USD uses row vectors. Conjugate the body-frame motion into the original glTF frame.
            self.groups.append((key[0] == "F", basis * Gf.Matrix4d().SetTranslate(-hub),
                                Gf.Matrix4d().SetTranslate(hub) * basis.GetInverse(), ops))

    def update(self, distance, steering):
        from pxr import Gf

        if self.previous == (distance, steering):
            return
        self.previous = distance, steering
        spin = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), math.degrees(distance / self.radius)))
        front = spin * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), steering))
        for turns, start, end, ops in self.groups:
            transform = start * (front if turns else spin) * end
            for op in ops:
                op.Set(transform)


class CityTrafficReplay(SceneReplay):
    """Play the complete City Demo animation, including pedestrians and ego pitch."""

    wheels = None

    def __init__(self, stage, start, *, loop=False, wheels=None, radius=None):
        import omni.timeline
        from pxr import Gf, Usd, UsdGeom
        from rigs.street import EGO

        if stage.GetRootLayer().customLayerData.get("osvScenario") != "nvidiaCityDemoTraffic":
            raise ValueError("Expected the NVIDIA City Demo traffic scene")
        self.tcps = stage.GetTimeCodesPerSecond()
        self.end = stage.GetEndTimeCode()
        if start * self.tcps >= self.end:
            raise ValueError("City Demo start time exceeds scene duration")
        self.elapsed = start
        self.parked_seconds = 0.
        self.loop = loop
        self.epoch = 0
        self.last = None
        self.hold = True
        self.history = deque(maxlen=128)
        self.timeline = omni.timeline.get_timeline_interface()
        # Read the original animated transform outside the session layer. Keep
        # the rendered rig at identity until the optical extrinsics are checked.
        self.source = Usd.Stage.Open(stage.GetRootLayer(), load=Usd.Stage.LoadNone)
        ego = self.source.GetPrimAtPath(EGO)
        self.pose = UsdGeom.Xformable(ego)
        self.yaw = ego.GetAttribute("xformOp:rotateZ")
        self.channels = [ego.GetAttribute("osv:" + name) for name in ("station", "speedKmh", "steeringDeg", "turn")]
        self.length = self.channels[0].Get(self.end)
        actor = UsdGeom.Xformable(stage.GetPrimAtPath(EGO))
        actor.ClearXformOpOrder()
        self.target = actor.AddTransformOp(opSuffix="liveTraffic")
        self.target.Set(Gf.Matrix4d(1.))
        if wheels:
            self.wheels = JuniperWheels(stage, EGO, wheels, radius)

    def move(self, now, hold):
        if self.last is not None:
            if self.hold:
                self.parked_seconds += now - self.last
            else:
                self.elapsed += now - self.last
        self.last, self.hold = now, hold
        # Rewind only USD animation. The live session, exposure times and
        # sequence numbers stay monotonic for the sender and the board.
        wrapped = self.loop and self.elapsed >= self.end / self.tcps
        if wrapped:
            self.elapsed %= self.end / self.tcps
            self.parked_seconds = 0.
            self.history.clear()
            self.epoch += 1
        self.seek(self.elapsed, hold)
        return wrapped

    def seek(self, seconds, hold):
        from pxr import Usd

        tick = min(self.end, seconds * self.tcps)
        # A stationary ego still needs fresh, synchronized RTX exposures.
        # Move the USD timeline independently during a stop. Keep that time
        # on departure so other traffic doesn't jump backwards until a new lap.
        self.timeline.set_current_time(seconds + self.parked_seconds)
        pose = self.pose.GetLocalTransformation(Usd.TimeCode(tick))
        self.target.Set(pose)
        station, speed, steering, turn = (attr.Get(tick) for attr in self.channels)
        if self.wheels:
            self.wheels.update(station, steering)
        parked = hold or tick >= self.end
        meta = dict(metres=station, routeLengthM=self.length, phase="traffic", steering=steering,
                    gear="P" if parked else "D", speedKmh=0. if parked else speed, turn=turn,
                    sceneSeconds=tick / self.tcps, epoch=self.epoch, poseTick=self.last)
        self.history.append((pose.ExtractTranslation(), math.radians(self.yaw.Get(tick)), meta))


class Nv12Recorder:
    """Save four synchronized, tightly packed NV12 planes and the corresponding board replay signals."""

    def __init__(self, directory, sides, fps, sonar_count):
        import csv
        from contextlib import ExitStack

        self.fps = fps
        directory.mkdir(parents=True, exist_ok=False)
        with ExitStack() as stack:
            self.streams = [stack.enter_context((directory / (side.lower() + ".nv12")).open("xb")) for side in sides]
            self.csv = csv.writer(stack.enter_context((directory / "vehicle.csv").open("x", newline="")),
                                  lineterminator="\n")
            self.csv.writerow(["time", "gear", "speed", "steering", "turn", "avm",
                               *(f"sonar{i}" for i in range(sonar_count)), "blindLeft", "blindRight"])
            self.files = stack.pop_all()

    def write(self, planes, meta):
        rows = meta["height"] * 3 // 2
        for i, stream in enumerate(self.streams):
            planes[i * rows:(i + 1) * rows, :meta["width"]].copy().tofile(stream)
        self.csv.writerow([(meta["seq"] - 1) / self.fps, meta["gear"], meta["speedKmh"], meta["steering"],
                           int(meta["turn"]), int(meta["avmButton"]), *meta["sonar"], *meta["blind"]])

    def close(self):
        self.files.close()
