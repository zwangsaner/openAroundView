"""Repair the narrow pavement corridor where the aerial survey cannot see the street."""

from concurrent.futures import ProcessPoolExecutor
from multiprocessing import get_context
from pathlib import Path
import shutil

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt
from scipy.spatial import cKDTree

from .melbourne_tiles import atlas_material


def grade_near_route(points, path, tree):
    distance, index = tree.query(points[:, :2], workers=2)
    return distance, points[:, 2] - path[index, 2]


def repair_tile(source, path):
    tree = cKDTree(path[:, :2])
    stage = Usd.Stage.Open(str(source))
    output = source.with_name(f"{source.stem}-road.usdc")
    repaired = Usd.Stage.CreateNew(str(output))
    repaired.GetRootLayer().TransferContent(stage.GetRootLayer())
    removed = 0
    for prim in repaired.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        points = np.asarray(mesh.GetPointsAttr().Get())
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
        faces = points[indices]
        centres = faces.mean(axis=1)
        distance, elevation = grade_near_route(centres, path, tree)
        # Leave the kerbs, building walls and overhead bridge spans intact. Remove the
        # low floating pieces of vegetation and captured vehicle bodies in the travel lane.
        low_obstruction = (distance < 2.55) & (elevation > .24) & (elevation < 3.12)
        keep = ~low_obstruction
        if not keep.any():
            prim.SetActive(False)
            removed += len(indices)
            continue
        normals = np.cross(faces[keep, 1] - faces[keep, 0], faces[keep, 2] - faces[keep, 0])
        smoothed = np.zeros_like(points)
        for corner in indices[keep].T:
            np.add.at(smoothed, corner, normals)
        length = np.linalg.norm(smoothed, axis=1)
        degenerate = length < 1e-8
        smoothed[degenerate] = (0., 0., 1.)
        length[degenerate] = 1.
        smoothed /= length[:, None]
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(smoothed))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        if not keep.all():
            uv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st")
            mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(indices[keep].ravel()))
            mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(keep.sum(), 3, dtype=np.int32)))
            if uv.GetInterpolation() == UsdGeom.Tokens.faceVarying:
                coords = np.asarray(uv.Get()).reshape(-1, 3, 2)[keep].reshape(-1, 2).copy()
                uv.Set(Vt.Vec2fArray.FromNumpy(coords))
        removed += int(low_obstruction.sum())
    repaired.GetRootLayer().Save()
    print(f"REPAIRED {source.stem}: cleared {removed:,} in-lane triangles", flush=True)
    return output.name, removed


def add_pavement(stage, directory, positions, stations, asphalt):
    # Extend the reconstructed grade below the observed pavement so it appears through gaps.
    forward = np.gradient(positions[:, :2], axis=0)
    forward /= np.linalg.norm(forward, axis=1, keepdims=True)
    half_width = 4.0
    left = forward[:, [1, 0]] * [-half_width, half_width]
    edges = np.repeat(positions[:, None, :], 2, axis=1)
    edges[:, 0, :2] -= left
    edges[:, 1, :2] += left
    edges[:, :, 2] -= .08
    vertices = edges.reshape(-1, 3).astype(np.float32)
    first = np.arange(len(stations) - 1, dtype=np.int32) * 2
    faces = np.column_stack([first, first + 2, first + 3, first + 1])
    surface = UsdGeom.Mesh.Define(stage, "/World/PavementUnderlay")
    surface.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(vertices))
    surface.CreateExtentAttr([Gf.Vec3f(*xyz.tolist()) for xyz in (vertices.min(0), vertices.max(0))])
    surface.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces), 4, dtype=np.int32)))
    surface.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.ravel()))
    surface.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    surface.CreateDoubleSidedAttr(True)
    uv = np.column_stack([np.repeat(stations / 2., 2), np.tile([0., half_width], len(stations))]).astype(np.float32)
    texcoords = UsdGeom.PrimvarsAPI(surface).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                          UsdGeom.Tokens.vertex)
    texcoords.Set(Vt.Vec2fArray.FromNumpy(uv))
    shutil.copyfile(asphalt, directory / "pavement.jpg")
    atlas_material(stage, surface, "/World/PavementMaterial", "pavement.jpg")
    shader = UsdShade.Shader.Get(stage, "/World/PavementMaterial/Atlas")
    for axis in ("S", "T"):
        shader.CreateInput(f"wrap{axis}", Sdf.ValueTypeNames.Token).Set("repeat")


def repair_corridor(stage, directory, tiles, positions, stations, asphalt):
    # Use independent USD processes for the geometry edits. The original conversion is the cache.
    source_paths = [Path(directory) / "tiles" / f"{tile['id']}.usdc" for tile in tiles if tile["triangles"]]
    with ProcessPoolExecutor(max_workers=4, mp_context=get_context("spawn")) as pool:
        jobs = [pool.submit(repair_tile, path, positions) for path in source_paths]
        cleaned = {path.stem: job.result() for path, job in zip(source_paths, jobs)}
    add_pavement(stage, directory, positions, stations, asphalt)
    return cleaned
