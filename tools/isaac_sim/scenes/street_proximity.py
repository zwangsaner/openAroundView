"""Geometric parking ranges from the static street mesh."""

import math
import numpy as np

from rigs.street import EGO


class StreetProximity:
    def __init__(self, stage, centres, vehicle):
        from pxr import Usd, UsdGeom

        self.sonar = vehicle.sonar
        self.max_range = vehicle.max_range
        margin = self.max_range + max(math.hypot(x, y) for x, y, _ in self.sonar)
        lower = centres.min(axis=0) - [margin, margin, 1]
        upper = centres.max(axis=0) + [margin, margin, 2]
        kept = []
        transforms = UsdGeom.XformCache(Usd.TimeCode.Default())
        for prim in stage.Traverse():
            if not prim.IsA(UsdGeom.Mesh) or prim.GetPath().HasPrefix(EGO):
                continue
            mesh = UsdGeom.Mesh(prim)
            pts = np.asarray(mesh.GetPointsAttr().Get(), dtype=float)
            if pts.size == 0:
                continue
            matrix = np.asarray(transforms.GetLocalToWorldTransform(prim))
            world = pts @ matrix[:3, :3] + matrix[3, :3]
            counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get(), dtype=int)
            indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), dtype=int)
            if np.all(counts == 3):
                triangles = indices.reshape(-1, 3)
            else:
                faces = np.split(indices, np.cumsum(counts)[:-1])
                triangles = np.asarray([(f[0], f[j], f[j+1]) for f in faces for j in range(1, len(f)-1)])
            if not len(triangles):
                continue
            xyz = world[triangles]
            nearby = np.all(xyz.max(axis=1) >= lower, axis=1) & np.all(xyz.min(axis=1) <= upper, axis=1)
            kept.append(xyz[nearby])
        xyz = np.concatenate(kept) if kept else np.empty((0, 3, 3))
        self.first = xyz[:, 0]
        self.edge1 = xyz[:, 1] - self.first
        self.edge2 = xyz[:, 2] - self.first
        self.min_z = xyz[:, :, 2].min(axis=1)
        self.max_z = xyz[:, :, 2].max(axis=1)
        self.count = len(self.first)

    def ranges(self, position, heading):
        # Bound the triangle set by the reach of all mounts, then intersect
        # the three horizontal rays per sonar together in one NumPy batch.
        if not hasattr(self, "_bounds"):
            vertices = np.stack((self.first, self.first + self.edge1, self.first + self.edge2))
            self._bounds = vertices.min(axis=0), vertices.max(axis=0)
            mounts = np.asarray(self.sonar, dtype=float)
            self._mounts = mounts[:, :2]
            self._radius = np.linalg.norm(self._mounts, axis=1).max()
            self._yaw = np.radians(mounts[:, 2:3] + np.array([-7., 0., 7.])).ravel()
        low, high = self._bounds
        x, y, z = position + np.array([0., 0., .48])
        reach = self.max_range + self._radius
        intersects = ((self.min_z <= z) & (z <= self.max_z) &
                      (low[:, 0] <= x + reach) & (high[:, 0] >= x - reach) &
                      (low[:, 1] <= y + reach) & (high[:, 1] >= y - reach))
        if not np.any(intersects):
            return [-1.] * len(self.sonar)
        first, edge1, edge2 = self.first[intersects], self.edge1[intersects], self.edge2[intersects]
        c, s = math.cos(heading), math.sin(heading)
        origins = self._mounts @ np.array([[c, s, 0.], [-s, c, 0.]]) + [x, y, z]
        yaw = self._yaw + heading
        directions = np.column_stack((np.cos(yaw), np.sin(yaw), np.zeros_like(yaw)))
        delta = np.repeat(origins, 3, axis=0)[:, None, :] - first
        p = np.cross(directions[:, None, :], edge2)
        det = np.einsum("ij,kij->ki", edge1, p)
        valid = np.abs(det) > 1e-7
        inv = np.divide(1., det, out=np.zeros_like(det), where=valid)
        u = np.einsum("kij,kij->ki", delta, p) * inv
        q = np.cross(delta, edge1)
        v = np.einsum("kij,kj->ki", q, directions) * inv
        t = np.einsum("ij,kij->ki", edge2, q) * inv
        valid &= (u >= 0) & (v >= 0) & (u + v <= 1) & (t > .02) & (t <= self.max_range)
        hits = np.where(valid, t, np.inf).reshape(len(self.sonar), -1).min(axis=1)
        return np.where(np.isfinite(hits), hits, -1.).tolist()
