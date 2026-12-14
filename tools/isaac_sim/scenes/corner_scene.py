"""Author the right-hand bend as an editable Isaac Sim USD stage."""

import math

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

from .street_drive import StreetDrive
from rigs.street import EGO, copy_rig


class StreetGeometry:
    def __init__(self, stage):
        self.stage = stage
        self.materials = {}
        UsdGeom.Scope.Define(stage, "/World/Materials")

    def material(self, name, color, roughness=.85):
        path = "/World/Materials/" + name
        material = UsdShade.Material.Define(self.stage, path)
        shader = UsdShade.Shader.Define(self.stage, path + "/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        self.materials[name] = (material, color)

    def paint(self, geometry, name):
        material, color = self.materials[name]
        UsdShade.MaterialBindingAPI.Apply(geometry.GetPrim()).Bind(material)
        geometry.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    def mesh(self, path, points, faces, material, collision=False):
        mesh = UsdGeom.Mesh.Define(self.stage, path)
        mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*point) for point in points]))
        mesh.CreateExtentAttr([Gf.Vec3f(*lims) for lims in (np.min(points, axis=0), np.max(points, axis=0))])
        mesh.CreateFaceVertexCountsAttr([len(face) for face in faces])
        mesh.CreateFaceVertexIndicesAttr([i for face in faces for i in face])
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        self.paint(mesh, material)
        if collision:
            UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
            UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)
        return mesh

    def box(self, path, position, size, material, collision=False):
        x, y, z = (v / 2 for v in size)
        points = [(-x, -y, -z), (x, -y, -z), (x, y, -z), (-x, y, -z),
                  (-x, -y, z), (x, -y, z), (x, y, z), (-x, y, z)]
        faces = [(3, 2, 1, 0), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        mesh = self.mesh(path, points, faces, material, collision)
        mesh.AddTranslateOp().Set(Gf.Vec3d(*position))

    def ribbon(self, path, route, start, end, right, left, top, material, bottom=None):
        stations = np.linspace(start, end, math.ceil((end - start) / .25) + 1)
        if bottom is None:
            section = ((right, top), (left, top))
            panels = ((0, 2, 3, 1),)
        else:
            section = ((right, bottom), (left, bottom), (left, top), (right, top))
            panels = ((3, 7, 6, 2), (0, 4, 7, 3), (1, 2, 6, 5), (0, 1, 5, 4))
        points = [route.road_point(s, u, z) for s in stations for u, z in section]
        width = len(section)
        faces = [tuple(width * i + j for j in panel) for i in range(len(stations) - 1) for panel in panels]
        if bottom is not None:
            faces.extend(((0, 3, 2, 1), tuple(len(points) - 4 + j for j in (0, 1, 2, 3))))
        self.mesh(path, points, faces, material, collision=bottom is not None)


def add_road(geometry, route):
    base = "/World/Road/"
    start, end = -12.0, route.length + 12.0
    geometry.box(base + "Base", (0, -6, -.16), (90., 90., .28), "Ground", collision=True)
    for name, right, left, z, material in (
        ("Asphalt", -2.25, 5.55, 0., "Asphalt"),
        ("InsideSidewalk", -4.25, -2.43, .14, "Paving"),
        ("InsideCurb", -2.43, -2.25, .15, "Curb"),
        ("OutsideCurb", 5.55, 5.73, .15, "Curb"),
        ("OutsideSidewalk", 5.73, 7.15, .14, "Paving"),
    ):
        geometry.ribbon(base + name, route, start, end, right, left, z, material, bottom=-.04)

    markings = base + "Markings/"
    for name, lateral in (("InsideEdge", -2.02), ("OutsideEdge", 5.32)):
        geometry.ribbon(markings + name, route, start, end, lateral - .05, lateral + .05, .003, "Paint")
    crossing = route.curve_end + 4.5
    for i, s in enumerate(np.arange(start + 1, end - 2, 3.8)):
        if s < crossing + 2.6 and s + 1.6 > crossing:
            continue
        geometry.ribbon(markings + f"Divider_{i:02}", route, s, s + 1.6, 2.18, 2.30, .003, "Amber")
    for i in range(9):
        u = -1.76 + i * .81
        geometry.ribbon(markings + f"Crosswalk_{i}", route, crossing, crossing + 2.6, u, u + .48, .003, "Paint")


def add_building(geometry, name, centre, footprint, floors, axis, side, material):
    path = f"/World/Buildings/{name}"
    UsdGeom.Xform.Define(geometry.stage, path)
    height = floors * 2.9
    geometry.box(path + "/Wall", (*centre, height / 2), (*footprint, height), material, collision=True)
    geometry.box(path + "/Cornice", (*centre, height), (*[v + .16 for v in footprint], .22), "Trim")
    face = 1 - axis
    columns = max(2, int(footprint[face] // 1.8))
    span = footprint[face] / columns
    for floor in range(floors):
        for bay in range(columns):
            xy = list(centre)
            xy[axis] += side * (footprint[axis] / 2 + .021)
            xy[face] += span * (bay + .5 - columns / 2)
            size = [.065, .065]
            size[face] = span * (.73 if floor == 0 else .58)
            geometry.box(path + f"/Window_{floor}_{bay}", (*xy, 1.65 + floor * 2.9),
                         (*size, 1.95 if floor == 0 else 1.42), "Window")
    xy = list(centre)
    xy[axis] += side * (footprint[axis] / 2 + .33)
    size = [.83, .83]
    size[face] = footprint[face] * .9
    geometry.box(path + "/Awning", (*xy, 2.85), (*size, .20), "Trim")


def add_streetscape(geometry, route):
    exit_x = route.road_point(route.length, 0)[0]
    for parameters in (
        ("CornerShop", (-4., -7.7), (10.2, 5.6), 3, 1, 1, "Brick"),
        ("InsideExit", (-1., -17.2), (6.5, 11.), 3, 0, 1, "Sandstone"),
        ("ApproachWest", (-14., 10.7), (13.4, 6.1), 3, 1, -1, "Sandstone"),
        ("ApproachEast", (1., 10.4), (13.2, 5.8), 4, 1, -1, "Plaster"),
        ("ExitNorth", (exit_x + 10.6, -6.8), (6.2, 12.), 4, 0, -1, "Plaster"),
        ("ExitSouth", (exit_x + 10.5, -21.4), (6.0, 13.), 3, 0, -1, "Brick"),
    ):
        add_building(geometry, *parameters)

    for i, s in enumerate((8.6, 10.3, 12., 13.7, 15.4, 17.1, 19.5, 21.9)):
        x, y, _ = route.road_point(s, -2.66)
        path = f"/World/StreetFurniture/Bollard_{i}"
        geometry.box(path, (x, y, .52), (.20, .20, .76), "Amber", collision=True)
        geometry.box(path + "/Cap", (0, 0, .26), (.21, .21, .14), "Trim")

    for i, (s, u) in enumerate(((1., 6.25), (8., 6.25), (18., 6.25), (29., 6.25), (27., -3.55))):
        x, y, _ = route.road_point(s, u)
        path = f"/World/StreetFurniture/Tree_{i}"
        geometry.box(path + "/Trunk", (x, y, 1.25), (.25, .25, 2.24), "Bark")
        for j, (dx, dy, z, radius) in enumerate(((0, 0, 3.45, 1.2), (.76, .3, 3.15, .79), (-.55, -.5, 3.2, .84))):
            leaf = UsdGeom.Sphere.Define(geometry.stage, path + f"/Crown_{j}")
            leaf.CreateRadiusAttr(radius)
            leaf.CreateExtentAttr([Gf.Vec3f(-radius), Gf.Vec3f(radius)])
            leaf.AddTranslateOp().Set(Gf.Vec3d(x + dx, y + dy, z))
            geometry.paint(leaf, "Leaves")


def bake_preview_drive(stage, fixture, route):
    copy_rig(fixture, stage.GetRootLayer())
    ego = UsdGeom.Xformable(stage.GetPrimAtPath(EGO))
    move = ego.AddTranslateOp(opSuffix="previewDrive")
    turn = ego.AddRotateZOp(opSuffix="previewDrive")
    drive = StreetDrive(route.half_trip)
    fps = 24
    frames = round(2 * route.half_trip * fps)
    stage.SetFramesPerSecond(fps)
    stage.SetTimeCodesPerSecond(fps)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(frames)
    for frame in range(frames + 1):
        centre, heading, _ = route.pose(drive.fraction_at(frame / fps) * route.length)
        move.Set(Gf.Vec3d(*centre), frame)
        turn.Set(math.degrees(heading), frame)
    move.Set(Gf.Vec3d(*route.pose(0)[0]))
    turn.Set(0.)


def write_corner_scene(output, fixture, route):
    stage = Usd.Stage.CreateInMemory()
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    for name in ("Road", "Buildings", "StreetFurniture", "Lighting"):
        UsdGeom.Xform.Define(stage, "/World/" + name)

    geometry = StreetGeometry(stage)
    for name, color in (
        ("Ground", (.24, .28, .24)), ("Asphalt", (.105, .125, .15)), ("Paving", (.42, .42, .39)),
        ("Curb", (.70, .67, .60)), ("Paint", (.90, .89, .81)), ("Amber", (.92, .53, .06)),
        ("Brick", (.43, .22, .14)), ("Sandstone", (.58, .43, .29)), ("Plaster", (.66, .70, .69)),
        ("Trim", (.09, .15, .18)), ("Bark", (.22, .12, .07)), ("Leaves", (.14, .34, .16)),
    ):
        geometry.material(name, color)
    geometry.material("Window", (.065, .12, .16), roughness=.32)
    add_road(geometry, route)
    add_streetscape(geometry, route)
    sky = UsdLux.DomeLight.Define(stage, "/World/Lighting/Sky")
    sky.CreateIntensityAttr(550.)
    sky.CreateColorAttr(Gf.Vec3f(.82, .90, 1.))
    sun = UsdLux.DistantLight.Define(stage, "/World/Lighting/Sun")
    sun.CreateIntensityAttr(1400.)
    sun.CreateAngleAttr(1.4)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(24, -36, -12))

    eye, target = Gf.Vec3d(11, 4, 50), Gf.Vec3d(-2, -7, 0.)
    overview = UsdGeom.Camera.Define(stage, "/World/Overview")
    overview.CreateFocalLengthAttr(24.)
    overview.CreateHorizontalApertureAttr(29.3)
    overview.CreateVerticalApertureAttr(18.3)
    overview.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0, 0, 1)).GetInverse())
    stage.GetRootLayer().customLayerData = {"cameraSettings": {"boundCamera": "/World/Overview"}}
    bake_preview_drive(stage, fixture, route)
    output.parent.mkdir(parents=True, exist_ok=True)
    if not stage.GetRootLayer().Export(str(output)):
        raise RuntimeError(f"Could not write the corner stage to {output}")
