"""Build an Isaac Sim district from LuST lanes, junctions and OSM footprints."""

import math
import xml.etree.ElementTree as ET
import zlib

import numpy as np
import shapely
from shapely.geometry import LineString, Polygon, box
from shapely.ops import substring
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade, Vt

from .luxembourg_traffic import HALF_SIZE, ORIGIN


class Surface:
    """Batch faces by material to avoid one USD draw primitive per window or lane mark."""

    def __init__(self):
        self.points = []
        self.counts = []

    def face(self, xyz):
        self.points.extend(xyz)
        self.counts.append(len(xyz))

    def pavement(self, area, z):
        triangles = shapely.constrained_delaunay_triangles(area)
        for part in shapely.get_parts(triangles):
            if part.geom_type != "Polygon":
                continue
            xy = part.exterior
            self.face([(x, y, z) for x, y in list(xy.coords if xy.is_ccw else xy.coords[::-1])[:-1]])

    def write(self, stage, name, color, collide=False):
        if not self.points:
            return
        mesh = UsdGeom.Mesh.Define(stage, "/World/City/" + name)
        points = np.asarray(self.points, dtype=np.float32)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
        mesh.CreateExtentAttr([Gf.Vec3f(*v.tolist()) for v in (points.min(0), points.max(0))])
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.asarray(self.counts, dtype=np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(len(points), dtype=np.int32)))
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        mat = UsdShade.Material.Define(stage, "/World/Materials/" + name)
        shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Surface"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.86)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
        if collide:
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())


def polygons(geometry):
    if geometry.geom_type == "Polygon" and not geometry.is_empty:
        yield shapely.orient_polygons(geometry)
    elif hasattr(geometry, "geoms"):
        for child in geometry.geoms:
            yield from polygons(child)


def wall_face(a, b, bottom, top):
    return [(*a, bottom), (*b, bottom), (*b, top), (*a, top)]


def building(shell, height, walls, roofs, glass):
    roofs.pavement(shell, height)
    for ring in (shell.exterior, *shell.interiors):
        coords = list(ring.coords)
        for a, b in zip(coords, coords[1:]):
            walls.face(wall_face(a, b, 0., height))
            dx, dy = b[0] - a[0], b[1] - a[1]
            length = math.hypot(dx, dy)
            if length < 3:
                continue
            ux, uy = dx / length, dy / length
            # A small reveal and margin keep adjacent windows and roofs separate.
            bays = max(1, int(length / 3.1))
            for bay in range(bays):
                x, y = a[0] + .035 * uy, a[1] - .035 * ux
                s, t = (bay + .16) * length / bays, (bay + .84) * length / bays
                left, right = (x + s * ux, y + s * uy), (x + t * ux, y + t * uy)
                for floor in range(int(height / 3.1)):
                    glass.face(wall_face(left, right, 1.0 + 3.1 * floor, 2.45 + 3.1 * floor))


def draw_dashes(surface, line):
    for start in np.arange(1., line.length - .4, 8.):
        dash = substring(line, start, min(start + 3., line.length))
        surface.pavement(dash.buffer(.065, cap_style="flat"), .018)


def build_map(stage, net, footprint_file):
    area = box(-HALF_SIZE, -HALF_SIZE, HALF_SIZE, HALF_SIZE)
    road_shapes = []
    marks, sidewalks, road, parking = (Surface() for _ in range(4))
    roads = junctions = lots = buildings = 0
    for edge in net.getEdges():
        if not edge.allows("passenger") or "tunnel" in edge.getType():
            continue
        lanes = edge.getLanes()
        edge_added = False
        for lane in lanes:
            line = LineString(np.asarray(lane.getShape()) - ORIGIN)
            line = line.intersection(area)
            if line.geom_type != "LineString" or line.is_empty or line.length < .1:
                continue
            width = lane.getWidth()
            road_shapes.append(line.buffer(width / 2, cap_style="flat", join_style="mitre"))
            edge_added = True
            border = line.offset_curve(width / 2, join_style="mitre")
            for piece in shapely.get_parts(border):
                if piece.geom_type == "LineString":
                    draw_dashes(marks, piece)
            if edge.getToNode().getType().startswith("traffic_light") and line.length > 2:
                p, q = line.interpolate(line.length - .8), line.interpolate(line.length - 1.5)
                direction = math.atan2(p.y - q.y, p.x - q.x)
                dx, dy = -.46 * width * math.sin(direction), .46 * width * math.cos(direction)
                bar = LineString([(p.x - dx, p.y - dy), (p.x + dx, p.y + dy)])
                marks.pavement(bar.buffer(.15, cap_style="flat"), .021)
        roads += int(edge_added)

    for node in net.getNodes():
        if len(node.getShape()) < 3:
            continue
        shape = Polygon(np.asarray(node.getShape()) - ORIGIN)
        if area.intersects(shape):
            road_shapes.append(shapely.make_valid(shape).intersection(area))
            junctions += 1
    asphalt = shapely.union_all(road_shapes).intersection(area)
    road.pavement(asphalt, 0.)
    pedestrian = asphalt.buffer(1.7, quad_segs=2).intersection(area).difference(asphalt)
    sidewalks.pavement(pedestrian, .12)
    for poly in polygons(pedestrian):
        for ring in (poly.exterior, *poly.interiors):
            xy = list(ring.coords)
            for a, b in zip(xy, xy[1:]):
                sidewalks.face(wall_face(a, b, -.015, .12))

    walls = [Surface() for _ in range(4)]
    roofs, glass = Surface(), Surface()
    # Use a spatial index so clipping a building only touches the nearby roads.
    tree = shapely.STRtree(road_shapes)
    for item in ET.parse(footprint_file).iter("poly"):
        kind = item.get("type")
        if kind not in ("parking", "building"):
            continue
        xy = np.fromstring(item.get("shape").replace(",", " "), sep=" ").reshape(-1, 2) - ORIGIN
        if len(xy) < 3 or np.any(xy.min(0) > HALF_SIZE) or np.any(xy.max(0) < -HALF_SIZE):
            continue
        shape = shapely.make_valid(Polygon(xy)).intersection(area)
        nearby = tree.query(shape, predicate="intersects")
        if len(nearby):
            shape = shape.difference(shapely.union_all([road_shapes[i] for i in nearby]).buffer(.25))
        key = zlib.crc32(item.get("id").encode())
        for poly in polygons(shape):
            if poly.area < 5:
                continue
            if kind == "parking":
                parking.pavement(poly, .014)
                lots += 1
            else:
                floors = 2 + key % (5 if poly.area > 190 else 3)
                building(poly, floors * 3.1 + .55, walls[key % len(walls)], roofs, glass)
                buildings += 1

    ground = Surface()
    ground.pavement(area, -.025)
    ground.write(stage, "Ground", (.24, .32, .19))
    # A box collider avoids cooking kilometre-long ground triangles in PhysX.
    floor = UsdGeom.Cube.Define(stage, "/World/City/GroundCollision")
    floor.CreateSizeAttr(1.)
    floor.AddTranslateOp().Set(Gf.Vec3d(0., 0., -.125))
    floor.AddScaleOp().Set(Gf.Vec3f(2 * HALF_SIZE, 2 * HALF_SIZE, .20))
    floor.MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    road.write(stage, "Carriageways", (.11, .12, .135), True)
    sidewalks.write(stage, "Sidewalks", (.46, .47, .46), True)
    marks.write(stage, "LaneMarkings", (.91, .90, .80))
    parking.write(stage, "CarParks", (.22, .24, .25))
    palette = ((.59, .42, .29), (.68, .66, .57), (.61, .36, .29), (.45, .51, .55))
    for i, (surface, color) in enumerate(zip(walls, palette)):
        surface.write(stage, f"Facades{i}", color, True)
    roofs.write(stage, "Roofs", (.23, .22, .21))
    glass.write(stage, "Windows", (.09, .17, .22))
    return dict(directedRoads=roads, junctions=junctions, buildingFootprints=buildings, carParks=lots)
