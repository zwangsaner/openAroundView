"""Install the calibrated rig and recover vehicle motion from the four rendered optical centres."""

import math

import numpy as np

EGO = "/World/Ego"
FISHEYES = ("FRONT", "RIGHT", "BACK", "LEFT")


def copy_rig(fixture, layer):
    from pxr import Sdf

    path = Sdf.Path(EGO)
    Sdf.CreatePrimInLayer(layer, path.GetParentPath())
    if not Sdf.CopySpec(fixture.GetRootLayer(), path, layer, path):
        raise RuntimeError("Could not install the existing sensor rig")


def rendered_pose(optical_centres, rig_offsets):
    local = rig_offsets[:, :2] - rig_offsets[:, :2].mean(axis=0)
    observed = optical_centres[:, :2] - optical_centres[:, :2].mean(axis=0)
    # Fit one Z rotation to the four baselines, independent of view-matrix axis conventions.
    yaw = math.atan2(local[:, 0] @ observed[:, 1] - local[:, 1] @ observed[:, 0],
                     np.sum(local * observed))
    c, s = math.cos(yaw), math.sin(yaw)
    centres = optical_centres - rig_offsets @ np.array(((c, s, 0), (-s, c, 0), (0, 0, 1)))
    spread = float(np.max(np.linalg.norm(centres - centres[0], axis=1)))
    return centres.mean(axis=0), yaw, spread
