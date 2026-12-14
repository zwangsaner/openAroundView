"""Low-speed out-and-back motion and position along a sampled street route."""

import math

import numpy as np


class RoadPath:
    def __init__(self, stations, centres, headings, curvatures):
        self.stations = np.asarray(stations)
        self.centres = np.asarray(centres)
        self.headings = np.asarray(headings)
        self.curvatures = np.asarray(curvatures)
        self.length = float(self.stations[-1])
        self.segments = np.diff(self.centres, axis=0)
        self.segment_lengths_squared = np.sum(self.segments ** 2, axis=1)

    def pose(self, station):
        centre = tuple(np.interp(station, self.stations, axis) for axis in self.centres.T)
        heading = float(np.interp(station, self.stations, self.headings))
        curvature = float(np.interp(station, self.stations, self.curvatures))
        return centre, heading, curvature

    def project(self, position):
        delta = position - self.centres[:-1]
        fraction = np.clip(np.sum(delta * self.segments, axis=1) / self.segment_lengths_squared, 0, 1)
        errors = np.linalg.norm(delta - fraction[:, None] * self.segments, axis=1)
        segment = int(errors.argmin())
        start, end = self.stations[segment:segment + 2]
        return float(start + fraction[segment] * (end - start)), float(errors[segment])


class StreetDrive:
    def __init__(self, half_trip=8.0):
        self.half_trip = half_trip
        self.elapsed = 0.0
        self.last_tick = None
        self.parked = True
        self.previous_distance = None
        self.gear, self.speed = "P", 0.0

    def fraction(self, tick, parked):
        if self.last_tick is not None and not self.parked:
            self.elapsed += tick - self.last_tick
        self.last_tick = tick
        self.parked = parked
        return self.fraction_at(self.elapsed)

    def fraction_at(self, elapsed):
        return 0.5 * (1 - math.cos(math.pi * elapsed / self.half_trip))

    def motion(self, distance, length):
        # The gear follows the pose in the exposure, including the pipeline delay.
        previous, self.previous_distance = self.previous_distance, distance
        if previous is not None and abs(distance - previous) >= 1e-6:
            speed = 3.6 * math.pi / self.half_trip * math.sqrt(max(0.0, distance * (length - distance)))
            self.gear = ("D" if distance > previous else "R") if speed >= .09 else "P"
            self.speed = speed if self.gear != "P" else 0.0
        elif self.parked:
            self.gear, self.speed = "P", 0.0
        return self.gear, self.speed
