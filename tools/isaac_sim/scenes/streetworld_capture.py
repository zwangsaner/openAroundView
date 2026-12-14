"""Convert a StreetWorld background, sky and tracked vehicles to native OpenUSD."""

import io
import json
import sys
import tempfile

import numpy as np
from PIL import Image
from pxr import Gf, UsdGeom


def get_converter(isaac):
    try:
        import usd_convert_gsplat
    except ImportError:
        paths = sorted((isaac / "extscache").glob("omni.kit.converter.gsplat-*/pip_prebundle"))
        if not paths:
            raise RuntimeError("Install usd-convert-gsplat or specify the Isaac Sim 6.2 root with --isaac")
        sys.path.insert(0, str(paths[-1]))
        import usd_convert_gsplat
    return usd_convert_gsplat


def metadata(archive, key):
    return json.loads(archive[key].tobytes())


def tensor_state(archive, key):
    import torch

    # The upstream optimizer stores numeric NumPy scalar values along with tensor weights.
    scalars = [(np.core.multiarray.scalar, "numpy.core.multiarray.scalar"),
               np.dtype, type(np.dtype("float64")), type(np.dtype("float32"))]
    with torch.serialization.safe_globals(scalars):
        return torch.load(io.BytesIO(archive[key].tobytes()), map_location="cpu", weights_only=True)


def background(archive, converter, origin, directory):
    with tempfile.NamedTemporaryFile(suffix=".ply", dir=directory) as ply:
        archive["background"].tofile(ply)
        ply.flush()
        data = converter.read_ply(ply.name)
    data.positions -= origin.astype(np.float32)
    converter.write_gaussian_splat_usd(data, str(directory / "Street.usdc"), prim_name="Street",
                                       up_axis="Z", sorting_mode_hint="cameraDistance")
    return data.count


def sky_texture(archive, path):
    cube = tensor_state(archive, "skymap")["params"]["sky_cube_map"].detach().numpy()
    # Sample the six OpenGL cubemap faces in the world frame used by nuScenes.
    height, width = 1024, 2048
    lon, lat = np.meshgrid((1 - (np.arange(width) + .5) / width * 2) * np.pi,
                           (.5 - (np.arange(height) + .5) / height) * np.pi)
    # OpenEXR longitude zero points +Z in a Y-up dome. OrientToStageUpAxis
    # rotates that to -Y for this Z-up drive; positive longitude points +X.
    x, y, z = np.cos(lat)*np.sin(lon), -np.cos(lat)*np.cos(lon), np.sin(lat)
    axis = np.argmax(np.abs([x, y, z]), axis=0)
    directions = ((x, -z, -y), (-x, z, -y), (y, x, z),
                  (-y, x, -z), (z, x, -y), (-z, -x, -y))
    image = np.empty((height, width, 3), np.uint8)
    for face, (major, sc, tc) in enumerate(directions):
        mask = (axis == face // 2) & (major > 0)
        denom = np.maximum(major[mask], 1e-7)
        s = np.clip(((sc[mask] / denom + 1) * cube.shape[2] / 2).astype(int), 0, cube.shape[2]-1)
        t = np.clip(((tc[mask] / denom + 1) * cube.shape[1] / 2).astype(int), 0, cube.shape[1]-1)
        image[mask] = np.rint(np.clip(cube[face, t, s], 0, 1) * 255).astype(np.uint8)
    Image.fromarray(image).save(path, quality=95)


def tracked_vehicles(archive, converter, stage, origin, directory, timeline):
    boxes = metadata(archive, "bounding_box")
    offsets = metadata(archive, "object_offset")
    tracks = []
    nonrigid = 0
    # Match StreetWorld's ordering (rigid first) and its nuScenes moving-vehicle
    # threshold of 0.1 m/s. Parked rigid vehicles are in the static street field.
    for name, box in boxes.items():
        keys = sorted(int(k) for k in box["local2world"])
        if len(keys) < 2:
            continue
        if box["type"] != "vehicle":
            nonrigid += 1
            continue
        poses = np.array([box["local2world"][str(k)] for k in keys]).reshape(-1, 4, 4)
        speed = np.linalg.norm(np.diff(poses[:, :3, 3], axis=0), axis=1) * 1e6 / np.diff(keys)
        if speed.mean() <= .1:
            continue
        if name in offsets:
            delta = np.array([offsets[name][str(k)] for k in keys])
            poses[:, :3, 3] += delta[:, :3, 3]
            poses[:, :3, :3] = delta[:, :3, :3] @ poses[:, :3, :3]
        tracks.append((name, np.asarray(keys), poses))
    states = tensor_state(archive, "objects")
    if len(tracks) + nonrigid != len(states):
        raise ValueError("Object weights and nuScenes tracks did not match")
    UsdGeom.Scope.Define(stage, "/World/Traffic")
    for i, ((name, times, poses), state) in enumerate(zip(tracks, states)):
        if len(state) != 12:
            raise ValueError(f"Expected rigid Gaussian weights for {name}")
        xyz, dc, rest, scales, rotations, opacity = [v.detach().numpy() for v in state[:6]]
        # Use the time-independent colour term; shapes and poses come from the capture.
        data = converter.GaussianSplatData(xyz, scales, rotations, opacity.ravel(), dc[:, 0, :],
                                          rest.transpose(0, 2, 1).reshape(len(xyz), -1))
        layer = f"Actor{i:03d}.usdc"
        converter.write_gaussian_splat_usd(data, str(directory / layer), prim_name="Vehicle", up_axis="Z",
                                           sorting_mode_hint="cameraDistance")
        actor = UsdGeom.Xform.Define(stage, f"/World/Traffic/Car{i:03d}")
        stage.DefinePrim(actor.GetPath().AppendChild("Appearance")).GetReferences().AddReference("./" + layer)
        tr, rz = actor.AddTranslateOp(), actor.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
        ticks = (times-timeline[0]) * 1e-6 * stage.GetTimeCodesPerSecond()
        headings = np.degrees(np.unwrap(np.arctan2(poses[:, 1, 0], poses[:, 0, 0])))
        for tick, xyz, heading in zip(ticks, poses[:, :3, 3]-origin, headings):
            tr.Set(Gf.Vec3d(*xyz.tolist()), float(tick))
            rz.Set(float(heading), float(tick))
        vis = actor.CreateVisibilityAttr()
        vis.Set(UsdGeom.Tokens.invisible, float(ticks[0] - .001))
        vis.Set(UsdGeom.Tokens.inherited, float(ticks[0]))
        vis.Set(UsdGeom.Tokens.invisible, float(ticks[-1] + .001))
        actor.GetPrim().SetCustomDataByKey("nuScenesTrack", name)
    return len(tracks)
