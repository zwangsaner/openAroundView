"""Prepare a local City Demo Model Y profile from the same decoded GLB used to author USD.

Run from the repository root with python3 -m tools.isaac_sim.prepare_city_vehicle.
The source model and derived local assets retain their original noncommercial licence.
"""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import struct

import numpy as np

from tools.avm.near_ground import near_ground_asset, road_limits

WHEELS = ("FL", "FR", "RL", "RR")


def read_source(path):
    raw = path.read_bytes()
    magic, version, total, size, tag = struct.unpack_from("<4sIII4s", raw)
    if (magic, version, total, tag) != (b"glTF", 2, len(raw), b"JSON"):
        raise ValueError("Expected the decoded Juniper GLB")
    data = json.loads(raw[20:20+size])
    binary = raw[20+size:]
    if data.get("extensionsRequired") or len(data["meshes"]) != 89 or binary[4:8] != b"BIN\0":
        raise ValueError("Use the decoded 89-mesh Juniper source, without meshopt compression")
    if any(k in n for n in data["nodes"] for k in ("translation", "rotation", "scale", "matrix")):
        raise ValueError("Expected the original untransformed Juniper mesh nodes")

    def array(index):
        a = data["accessors"][index]
        view = data["bufferViews"][a["bufferView"]]
        offset = 8 + view.get("byteOffset", 0) + a.get("byteOffset", 0)
        dtype = np.dtype({5123: "<u2", 5125: "<u4", 5126: "<f4"}[a["componentType"]])
        n = {"VEC3": 3, "SCALAR": 1}[a["type"]]
        return np.ndarray((a["count"], n), dtype, binary, offset,
                          (view.get("byteStride", n * dtype.itemsize), dtype.itemsize))

    meshes = []
    for mesh in data["meshes"]:
        prim, = mesh["primitives"]
        p = array(prim["attributes"]["POSITION"])
        # Original Juniper faces -Z. Convert to +X forward, +Y left, +Z up for projection.
        xyz = p[:, [2, 0, 1]] * [-1., -1., 1.]
        meshes.append((xyz, array(prim["indices"]).reshape(-1, 3), data["materials"][prim["material"]]["name"]))
    return data, binary, meshes


def group_wheels(meshes):
    groups = {key: dict(parts=[]) for key in WHEELS}
    for i, (points, _, material) in enumerate(meshes):
        centre = (points.max(0) + points.min(0)) / 2
        if material not in ("tire_rubber", "wheel_finish", "brake_caliper", "brake_rotor"):
            continue
        if abs(abs(centre[0])-1.45) > .35 or abs(abs(centre[1])-.81) > .2 or centre[2] > .65:
            continue
        group = groups[("F" if centre[0] > 0 else "R") + ("L" if centre[1] > 0 else "R")]
        group["parts"].append(i)
        if material == "tire_rubber":
            group["hub"] = centre.tolist()
            group["radius"] = float(np.ptp(points[:, 2]) / 2)
    if any("hub" not in group or len(group["parts"]) != 9 for group in groups.values()):
        raise ValueError("Juniper wheel grouping differs from the City Demo scene")
    return groups


def cockpit_model(data, binary, groups):
    # A proper 180-degree yaw changes both axes and preserves winding and normals.
    root, = data["scenes"][0]["nodes"]
    data["nodes"][root]["rotation"] = [0, 1, 0, 0]
    for key, group in groups.items():
        for i in group["parts"]:
            data["meshes"][i]["name"] = f"wheel_{key}_mesh-{i}"
    for material in data["materials"]:
        if material["name"] == "exterior_paint":
            material["pbrMetallicRoughness"]["baseColorFactor"] = [.19, .23, .27, 1.]
    header = json.dumps(data, separators=(",", ":")).encode()
    header += b" " * (-len(header) % 4)
    return struct.pack("<4sIII4s", b"glTF", 2, 20+len(header)+len(binary), len(header), b"JSON") + header + binary


def steering_limits(meshes, groups, cameras, angles):
    front = {i: groups[k]["hub"] for k in ("FL", "FR") for i in groups[k]["parts"]}
    body = [(p, t) for i, (p, t, _) in enumerate(meshes) if i not in front]
    fixed = {name: road_limits(camera, body) for name, camera in cameras.items()}
    for degrees in angles:
        c, s = np.cos(np.deg2rad(degrees)), np.sin(np.deg2rad(degrees))
        wheels = []
        for i, hub in front.items():
            points, triangles, material = meshes[i]
            if material == "tire_rubber":
                wheels.append(((points-hub) @ [[c, s, 0], [-s, c, 0], [0, 0, 1]] + hub, triangles))
        yield {name: np.minimum(fixed[name], road_limits(camera, wheels)) for name, camera in cameras.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path("build/isaac-hd/assets/ModelYJuniper.glb"))
    parser.add_argument("--credits", type=Path, default=Path("build/isaac-city-traffic/scene/ModelYJuniper-CREDITS.md"))
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    dest = args.output
    dest.mkdir(parents=True, exist_ok=True)
    data, binary, meshes = read_source(args.source)
    groups = group_wheels(meshes)
    profile = json.loads(args.profile.read_text())
    body = profile["vehicle"]
    length = body["wheelbaseM"] + body["frontOverhangM"] + body["rearOverhangM"]
    xyz = np.vstack([m[0] for m in meshes])
    if not np.allclose(np.ptp(xyz[:, :2], axis=0), [length, body["bodyWidthM"]], atol=.001):
        raise ValueError("Vehicle profile must have the same length and full width as the USD")
    calibration = json.loads(args.calibration.read_text())
    max_degrees = 35
    cameras = calibration["cameras"]
    limits = list(steering_limits(meshes, groups, cameras, range(-max_degrees, max_degrees+1, 5)))
    for name, camera in cameras.items():
        # The board has a static sampling grid. Only retain rays clear throughout the sweep.
        limit = np.min([v[name] for v in limits], axis=0).tolist()
        camera["groundBottom"] = limit
        print(name, "road cutoff, rows", np.rint(np.percentile(limit, [0, 50, 100])*camera["imageSize"][1]))
    glb = cockpit_model(data, binary, groups)
    (dest/"model.glb").write_bytes(glb)
    shutil.copyfile(args.credits, dest/"CREDITS.md")
    (dest/"calibration.json").write_text(json.dumps(calibration, indent=2)+"\n")
    near = near_ground_asset(cameras, length, body["bodyWidthM"], limits, max_degrees, glb,
                             (dest/"calibration.json").read_bytes())
    (dest/"near-ground.bin").write_bytes(near)
    profile.setdefault("files", {}).update(model="model.glb", calibration="calibration.json", surface="surface.bin.z")
    profile.setdefault("rendering", {})["nativeGeometry"] = True
    profile["simulation"] = {"juniperWheels": groups}
    (dest/"vehicle.json").write_text(json.dumps(profile, indent=2)+"\n")
    print("GLB", hashlib.sha256(glb).hexdigest(), "wheel hubs", [g["hub"] for g in groups.values()])


if __name__ == "__main__":
    main()
