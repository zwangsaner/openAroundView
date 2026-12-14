"""Convert cropped City of Melbourne OBJ tiles to atlased, metre-scale OpenUSD."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from io import BytesIO
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import zipfile

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt
from scipy.spatial import cKDTree


FACE = np.dtype([("points", "<u4", (3,)), ("material", "<u4"), ("uv", "<f4", (3, 2))])
ATLAS_SIZE = 4096
GUTTER = 4


def sample_path(xy, step):
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))]
    stations = np.linspace(0., distance[-1], int(np.ceil(distance[-1] / step)) + 1)
    return np.column_stack([np.interp(stations, distance, coordinate) for coordinate in xy.T])


def material_files(archive, tile):
    files = {}
    with archive.open(f"{tile}/{tile}.mtl") as stream:
        for raw in stream:
            key, _, value = raw.decode().strip().partition(" ")
            if key == "newmtl":
                name = value.strip()
            if key == "map_Kd":
                files[name] = f"{tile}/{value.strip()}"
    return files


def read_mesh(archive, tile, parser, route, margin, directory):
    source = f"{tile}/{tile}.obj"
    args = [str(parser), *map(str, (*route["origin"], *route["xy"][0], *route["xy"][-1], margin))]
    with archive.open(source) as stream, tempfile.TemporaryFile(dir=directory) as binary:
        with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=binary) as process:
            try:
                shutil.copyfileobj(stream, process.stdin, 1024 * 1024)
            except BrokenPipeError:
                pass
            process.stdin.close()
            if process.wait():
                raise ValueError(f"OBJ parsing failed for {tile}")
        binary.seek(0)
        vertices, count, materials = np.fromfile(binary, dtype="<u4", count=3)
        points = np.fromfile(binary, dtype="<f4", count=int(vertices) * 3).reshape(-1, 3)
        faces = np.fromfile(binary, dtype=FACE, count=int(count))
        names = binary.read().decode().splitlines()
    if len(names) != materials or len(faces) != count:
        raise ValueError(f"Unexpected parsed mesh size for {tile}")
    return points, faces, names


def route_distances(points, faces, route_line, material_count):
    # Query the centre of each triangle in batches to avoid expanding all its vertices at once.
    tree = cKDTree(sample_path(route_line, 2.5))
    distances = np.full(material_count, np.inf)
    road = []
    for first in range(0, len(faces), 200_000):
        batch = faces[first:first + 200_000]
        triangles = points[batch["points"]]
        nearest, _ = tree.query(triangles.mean(axis=1)[:, :2], workers=2)
        np.minimum.at(distances, batch["material"], nearest)
        nearby = triangles[nearest < 13.]
        ab, ac = nearby[:, 1] - nearby[:, 0], nearby[:, 2] - nearby[:, 0]
        normal = np.cross(ab, ac)
        horizontal = np.abs(normal[:, 2]) > .90 * np.linalg.norm(normal, axis=1)
        road.append(nearby[horizontal])
    return distances, np.concatenate(road)


def texture_pages(archive, files, names, distances):
    textures = []
    for index in np.flatnonzero(np.isfinite(distances)):
        with Image.open(BytesIO(archive.read(files[names[index]]))) as source:
            image = source.convert("RGB")
        divisor = 4 if distances[index] > 88 else 2 if distances[index] > 38 else 1
        width, height = (max(8, min(ATLAS_SIZE - 2 * GUTTER, n // divisor)) for n in image.size)
        if (width, height) != image.size:
            image = image.resize((width, height), Image.Resampling.LANCZOS)
        textures.append((index, image))
    textures.sort(key=lambda pair: pair[1].height, reverse=True)
    page = np.full((ATLAS_SIZE, ATLAS_SIZE, 3), 90, dtype=np.uint8)
    left = top = row_height = 0
    layout = {}
    for index, image in textures:
        width, height = image.size
        padded_width, padded_height = width + 2 * GUTTER, height + 2 * GUTTER
        if left + padded_width > ATLAS_SIZE:
            top += row_height
            left = row_height = 0
        if top + padded_height > ATLAS_SIZE:
            yield page, layout
            page = np.full_like(page, 90)
            layout = {}
            left = top = row_height = 0
        page[top:top + padded_height, left:left + padded_width] = np.pad(
            np.asarray(image), ((GUTTER, GUTTER), (GUTTER, GUTTER), (0, 0)), mode="edge")
        layout[index] = (left + GUTTER, top + GUTTER, width, height)
        left += padded_width
        row_height = max(row_height, padded_height)
    if layout:
        yield page, layout


def atlas_material(stage, mesh, path, filename):
    mat = UsdShade.Material.Define(stage, path)
    uv = UsdShade.Shader.Define(stage, f"{path}/UV")
    uv.CreateIdAttr("UsdPrimvarReader_float2")
    uv.CreateInput("varname", Sdf.ValueTypeNames.String).Set("st")
    texture = UsdShade.Shader.Define(stage, f"{path}/Atlas")
    texture.CreateIdAttr("UsdUVTexture")
    texture.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(f"./{filename}"))
    texture.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB")
    texture.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), "result")
    surface = UsdShade.Shader.Define(stage, f"{path}/Surface")
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(texture.ConnectableAPI(), "rgb")
    surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.95)
    mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)


def atlas_mesh(stage, key, points, faces, layout, count):
    remap = np.zeros((count, 4), dtype=np.float32)
    ids = list(layout)
    remap[ids] = [layout[index] for index in ids]
    faces = faces[remap[faces["material"], 2] > 0]
    rectangles = remap[faces["material"]]
    uv = faces["uv"]
    np.clip(uv, 0, 1, out=uv)
    uv[..., 0] = (rectangles[:, :1] + .5 + uv[..., 0] * (rectangles[:, 2:3] - 1)) / ATLAS_SIZE
    uv[..., 1] = 1 - (rectangles[:, 1:2] + .5 + (1 - uv[..., 1]) * (rectangles[:, 3:4] - 1)) / ATLAS_SIZE
    used = np.unique(faces["points"])
    indexes = np.empty(len(points), dtype=np.int32)
    indexes[used] = np.arange(len(used), dtype=np.int32)
    vertices = points[used]
    mesh = UsdGeom.Mesh.Define(stage, f"/Tile/Mesh_{key}")
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(vertices))
    mesh.CreateExtentAttr([Gf.Vec3f(*xyz.tolist()) for xyz in (vertices.min(0), vertices.max(0))])
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces), 3, dtype=np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indexes[faces["points"].ravel()]))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateDoubleSidedAttr(True)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                                UsdGeom.Tokens.faceVarying)
    st.Set(Vt.Vec2fArray.FromNumpy(uv.reshape(-1, 2).copy()))
    return mesh


def convert(tile, args, route):
    directory = args.output / "tiles"
    layer = directory / f"{tile}.usdc"
    ground = args.ground / f"{tile}.npy"
    report = args.ground / f"{tile}.json"
    if report.is_file() and ground.is_file() and layer.is_file():
        return json.loads(report.read_text())
    with zipfile.ZipFile(args.source.parent / "tiles" / f"{tile}.zip") as archive:
        points, faces, names = read_mesh(archive, tile, args.parser, route, args.margin, args.ground)
        if not len(faces):
            return {"id": tile, "triangles": 0, "atlases": 0}
        print(f"CROPPED {tile} {len(faces):,} triangles", flush=True)
        local = np.asarray(route["xy"]) - route["origin"]
        distances, road = route_distances(points, faces, local, len(names))
        np.save(ground, road, allow_pickle=False)
        stage = Usd.Stage.CreateNew(str(layer))
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Tile").GetPrim())
        UsdGeom.Scope.Define(stage, "/Tile/Looks")
        atlas_count = 0
        for atlas_count, (rgb, layout) in enumerate(texture_pages(archive, material_files(archive, tile),
                                                                   names, distances), 1):
            filename = f"{tile}-{atlas_count}.jpg"
            Image.fromarray(rgb).save(directory / filename, quality=90, subsampling=0)
            mesh = atlas_mesh(stage, atlas_count, points, faces, layout, len(names))
            atlas_material(stage, mesh, f"/Tile/Looks/Material_{atlas_count}", filename)
        stage.GetRootLayer().Save()
    record = {"id": tile, "triangles": len(faces), "roadTriangles": len(road), "atlases": atlas_count,
              "usdBytes": layer.stat().st_size}
    report.write_text(json.dumps(record) + "\n")
    print("CONVERTED", record, flush=True)
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Route manifest and original tile index")
    parser.add_argument("--parser", type=Path, required=True, help="Compiled crop_photomesh")
    parser.add_argument("--output", type=Path, required=True, help="Scene asset directory")
    parser.add_argument("--ground", type=Path, required=True, help="Intermediate road triangles and conversion reports")
    parser.add_argument("--margin", type=float, default=125.)
    parser.add_argument("--workers", type=int, default=4)
    args = parser.parse_args()
    (args.output / "tiles").mkdir(parents=True, exist_ok=True)
    args.ground.mkdir(parents=True, exist_ok=True)
    route = json.loads(args.source.read_text())
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = [pool.submit(convert, row["id"], args, route) for row in route["tiles"]]
        report = [job.result() for job in jobs]
    (args.ground / "tiles.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
