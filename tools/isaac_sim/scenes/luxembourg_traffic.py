"""Generate a reproducible drive on the LuST passenger-car network with SUMO."""

import math
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, Sdf, UsdGeom


# Metres in the original LuST SUMO coordinate system.
ORIGIN = np.array([6700., 6700.])
HALF_SIZE = 1250.
VIA = ("-32750#9", "-31556", "-30814", "--31986")
CAR_LENGTH = 4.866
WHEELBASE = 2.79
TICKS_PER_SECOND = 10


def make_routes(net, output):
    """Join real directed edges via legal passenger connections, including junctions."""
    circuit = []
    for start, finish in zip(VIA, VIA[1:] + VIA[:1]):
        edges, _ = net.getShortestPath(net.getEdge(start), net.getEdge(finish), vClass="passenger")
        if not edges:
            raise ValueError(f"No route from {start} to {finish}")
        circuit.extend(edge.getID() for edge in edges[:-1])

    routes = ET.Element("routes")
    ET.SubElement(routes, "vType", id="sedan", vClass="passenger", length=str(CAR_LENGTH),
                  width="1.90", maxSpeed="11.11", accel="2.0", decel="4.5", sigma="0.2")
    # Insert a lead car on the same lane and distribute the others around the circuit.
    starts = [("Lead", 0, 28), ("Ego", 0, 4)]
    starts += [(f"Car{i:02d}", i * len(circuit) // 8, 4) for i in range(1, 8)]
    for name, edge, pos in starts:
        vehicle = ET.SubElement(routes, "vehicle", id=name, type="sedan", depart="0",
                                departLane="0", departPos=str(pos), departSpeed="2.0")
        path = circuit[edge:] + circuit[:edge]
        path = path + [path[0]] if name == "Ego" else path * 3
        ET.SubElement(vehicle, "route", edges=" ".join(path))
    ET.ElementTree(routes).write(output, encoding="utf-8", xml_declaration=True)
    return len(circuit), [s[0] for s in starts]


def simulate(net, network_file, work, sumo):
    edges, names = make_routes(net, work / "routes.xml")
    subprocess.run([
        str(sumo), "-n", str(network_file), "-r", str(work / "routes.xml"),
        "--seed", "42", "--step-length", str(1 / TICKS_PER_SECOND), "--end", "900", "--lanechange.duration", "3",
        "--time-to-teleport", "-1", "--no-step-log", "--xml-validation", "never",
        "--fcd-output", str(work / "drive.xml"), "--fcd-output.signals", "--precision", "5",
        "--collision-output", str(work / "collisions.xml"), "--tripinfo-output", str(work / "trips.xml"),
    ], check=True)
    trip = ET.parse(work / "trips.xml").find(".//tripinfo[@id='Ego']")
    if trip is None:
        raise ValueError("The ego vehicle did not finish the LuST circuit")
    tracks = {name: [] for name in names}
    for _, step in ET.iterparse(work / "drive.xml", events=("end",)):
        if step.tag != "timestep":
            continue
        vehicles = {v.get("id"): v for v in step}
        # All actors must exist throughout the exported interval.
        if set(vehicles) == set(names):
            tick = round(float(step.get("time")) * TICKS_PER_SECOND)
            for name, car in vehicles.items():
                heading = math.radians(90 - float(car.get("angle")))
                # SUMO records the centre of the front bumper. USD uses body centre.
                x = float(car.get("x")) - ORIGIN[0] - CAR_LENGTH / 2 * math.cos(heading)
                y = float(car.get("y")) - ORIGIN[1] - CAR_LENGTH / 2 * math.sin(heading)
                if max(abs(x), abs(y)) > HALF_SIZE - CAR_LENGTH:
                    raise ValueError(f"{name} exited the rendered district")
                tracks[name].append((tick, x, y, heading, float(car.get("speed")), int(car.get("signals"))))
        elif tracks["Ego"]:
            break
        step.clear()
    ticks = [p[0] for p in tracks["Ego"]]
    if len(ticks) < 2 or ticks[-1] - ticks[0] != len(ticks) - 1:
        raise ValueError("Incomplete SUMO trajectory")
    if any(float(c.get("time")) <= ticks[-1] / TICKS_PER_SECOND
           for c in ET.parse(work / "collisions.xml").iter("collision")):
        raise ValueError("SUMO reported a vehicle collision during the exported drive")
    return tracks, edges


def author_traffic(stage, tracks):
    for name, samples in tracks.items():
        path = "/World/Ego" if name == "Ego" else "/World/Traffic/" + name
        actor = UsdGeom.Xform.Define(stage, path)
        model = stage.DefinePrim(path + "/Vehicle", "Xform")
        model.GetReferences().AddReference("./Lexus.usdc")
        model.SetInstanceable(True)
        translate = actor.AddTranslateOp()
        rotate = actor.AddRotateZOp(UsdGeom.XformOp.PrecisionDouble)
        times, x, y, angles, speed, signals = np.asarray(samples).T
        ticks = (times - times[0]).astype(int)
        yaw = np.unwrap(angles)
        translate.Set(Gf.Vec3d(x[0], y[0], 0))
        rotate.Set(float(np.degrees(yaw[0])))
        for tick, px, py, direction in zip(ticks.tolist(), x, y, np.degrees(yaw)):
            translate.Set(Gf.Vec3d(px, py, 0), tick)
            rotate.Set(float(direction), tick)
        if name != "Ego":
            continue
        distance = np.r_[0., np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
        travel = np.gradient(distance)
        curvature = np.divide(np.gradient(yaw), travel, out=np.zeros_like(travel), where=travel > .015)
        turn_bits = signals.astype(int)
        # The cockpit encodes left as 1 and right as 2. SUMO uses the opposite bits.
        turn = ((turn_bits & 1) << 1) | ((turn_bits & 2) >> 1)
        for key, values, kind in (("station", distance, Sdf.ValueTypeNames.Double),
                                  ("speedKmh", speed * 3.6, Sdf.ValueTypeNames.Double),
                                  ("steeringDeg", np.degrees(np.arctan(WHEELBASE * curvature)), Sdf.ValueTypeNames.Double),
                                  ("turn", turn, Sdf.ValueTypeNames.Int)):
            attr = actor.GetPrim().CreateAttribute("osv:" + key, kind)
            for tick, val in zip(ticks.tolist(), values.tolist()):
                attr.Set(val, tick)
    stage.SetTimeCodesPerSecond(TICKS_PER_SECOND)
    stage.SetFramesPerSecond(30)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(len(tracks["Ego"]) - 1)
