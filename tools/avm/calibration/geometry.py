"""Double-precision versions of the two projections accepted by avm::readRig."""

import cv2
import numpy as np


def vector(camera):
    model = camera.get("model", "EQUIDISTANT")
    if model not in ("EQUIDISTANT", "MEI"):
        raise ValueError("Unknown camera model")
    k = np.array([*camera["intrinsics"], *camera["distortion"], camera["xi"] if model == "MEI" else 0], float)
    if len(camera["intrinsics"]) != 4 or k.shape != (9,) or not np.isfinite(k).all() or min(k[:2]) <= 0:
        raise ValueError("Invalid intrinsics")
    return k


def project(camera, points, pose):
    k = vector(camera)
    p = points @ cv2.Rodrigues(pose[:3])[0].T + pose[3:]
    x, y, z = p.T
    a, b, c, d = k[4:8]
    if camera.get("model") == "MEI":
        depth = z + k[8] * np.linalg.norm(p, axis=1)
        if np.any(depth <= 0):
            raise ValueError("Outside MEI projection domain")
        x, y = x / depth, y / depth
        s = x * x + y * y
        radial = 1 + s * (a + s * b)
        xy = np.column_stack(
            (
                x * radial + 2 * c * x * y + d * (s + 2 * x * x),
                y * radial + 2 * d * x * y + c * (s + 2 * y * y),
            )
        )
    else:
        r = np.hypot(x, y)
        theta = np.arctan2(r, z)
        s = theta**2
        radius = theta * (1 + s * (a + s * (b + s * (c + s * d))))
        xy = p[:, :2] * np.divide(radius, r, out=np.zeros_like(r), where=r > 0)[:, None]
    return xy * k[:2] + k[2:4]


def rays(camera, uv):
    k = vector(camera)
    xy = (uv - k[2:4]) / k[:2]
    if camera.get("model") == "MEI":
        xy = cv2.undistortPointsIter(xy[:, None, :], np.eye(3), k[4:8], None, None, (3, 50, 1e-12))[:, 0]
        s = (xy**2).sum(axis=1)
        disc = 1 + (1 - k[8] ** 2) * s
        if np.any(disc < 0):
            raise ValueError("MEI inverse outside valid circle")
        scale = (k[8] + np.sqrt(disc)) / (1 + s)
        out = np.column_stack((xy * scale[:, None], scale - k[8]))
    else:
        # First positive derivative root terminates the invertible branch.
        a, b, c, d = k[4:8]
        roots = np.roots([9 * d, 7 * c, 5 * b, 3 * a, 1])
        limit = min([np.pi] + [np.sqrt(t.real) for t in roots if abs(t.imag) < 1e-8 and t.real > 0])
        radius = np.linalg.norm(xy, axis=1)
        lo, hi = np.zeros_like(radius), np.full_like(radius, limit)
        for _ in range(44):
            theta = (lo + hi) / 2
            s = theta**2
            below = theta * (1 + s * (a + s * (b + s * (c + s * d)))) < radius
            lo, hi = np.where(below, theta, lo), np.where(below, hi, theta)
        scale = np.divide(np.sin(theta), radius, out=np.zeros_like(radius), where=radius > 0)
        out = np.column_stack((xy * scale[:, None], np.cos(theta)))
    error = np.linalg.norm(project(camera, out, np.zeros(6)) - uv, axis=1)
    if not np.isfinite(error).all() or error.max() > 0.01:
        raise ValueError("Lens inverse is not reliable over observed angles")
    return out


def initial_pose(camera, points):
    """Pose seed in a virtual pinhole frame, followed by a change of optical basis."""
    dirs = rays(camera, points[:, 3:])
    axis = dirs.mean(axis=0)
    axis /= np.linalg.norm(axis)
    right = np.cross(np.eye(3)[np.argmin(abs(axis))], axis)
    right /= np.linalg.norm(right)
    basis = np.array([right, np.cross(axis, right), axis])
    local = dirs @ basis.T
    valid = local[:, 2] > 0.15
    obj = np.ascontiguousarray(points[valid, :3])
    if len(obj) < 6 or np.linalg.matrix_rank(obj - obj.mean(axis=0)) < 2:
        raise ValueError("Need a wider distribution of target corners for pose initialization")
    xy = local[valid, :2] / local[valid, 2:]
    ok, r, t, inliers = cv2.solvePnPRansac(
        obj, xy, np.eye(3), None, reprojectionError=0.035, iterationsCount=200, flags=cv2.SOLVEPNP_EPNP
    )
    if not ok or len(inliers) < 6:
        raise ValueError("PnP initialization failed")
    keep = inliers.ravel()
    ok, r, t = cv2.solvePnP(obj[keep], xy[keep], np.eye(3), None, r, t, True)
    if not ok or np.median((obj @ cv2.Rodrigues(r)[0].T + t.ravel())[:, 2]) <= 0:
        raise ValueError("Invalid target depth")
    return np.r_[cv2.Rodrigues(basis.T @ cv2.Rodrigues(r)[0])[0].ravel(), (basis.T @ t).ravel()]


def optical_pose(camera):
    rot = np.array(camera["worldFromOptical"], float).T.copy()
    center = np.array(camera["cameraWorld"], float)
    if (
        center.shape != (3,)
        or rot.shape != (3, 3)
        or not np.isfinite(center).all()
        or center[2] <= 0
        or not np.allclose(rot.T @ rot, np.eye(3), atol=1e-4)
        or np.linalg.det(rot) < 0.999
    ):
        raise ValueError("Invalid optical-to-body transform")
    return np.r_[cv2.Rodrigues(rot)[0].ravel(), -rot @ center]


def ground(camera, uv, z):
    dirs = rays(camera, uv) @ np.asarray(camera["worldFromOptical"]).T
    center = np.array(camera["cameraWorld"])
    if np.any(dirs[:, 2] >= -1e-6) or np.any(z >= center[2]):
        raise ValueError("Check points must lie below the camera")
    return center[:2] + dirs[:, :2] * ((z - center[2]) / dirs[:, 2])[:, None]
