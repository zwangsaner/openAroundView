"""Road and vehicle coordinates for the right-hand bend, in metres and radians."""

import math

import numpy as np

from .street_drive import RoadPath


class CornerRoute(RoadPath):
    radius = 6.5
    transition = 1.6
    curve_start = 11.0
    half_trip = 18.0
    name = "城市右弯"

    def __init__(self, rear_axle_to_center):
        self.curve_end = self.curve_start + math.pi / 2 * self.radius + self.transition
        end = self.curve_end + 9.0
        stations = np.unique(np.r_[np.linspace(0, end, math.ceil(end / .05) + 1),
                                  self.curve_start, self.curve_start + self.transition,
                                  self.curve_end - self.transition, self.curve_end])
        heading = self.heading_at(stations)
        middle = self.heading_at((stations[1:] + stations[:-1]) / 2)
        step = np.diff(stations)
        self.axles = np.column_stack((np.r_[-self.curve_start, -self.curve_start + np.cumsum(step * np.cos(middle))],
                                     np.r_[0., np.cumsum(step * np.sin(middle))]))
        centre = self.axles + rear_axle_to_center * np.column_stack((np.cos(heading), np.sin(heading)))
        curvatures = -np.clip(np.minimum(stations - self.curve_start, self.curve_end - stations)
                              / self.transition, 0, 1) / self.radius
        super().__init__(stations, np.column_stack((centre, np.zeros(len(stations)))), heading, curvatures)

    def heading_at(self, station):
        # Curvature ramps linearly at entry and exit and is constant between them.
        into_turn = np.clip(station, self.curve_start, self.curve_end) - self.curve_start
        remaining = self.curve_end - self.curve_start - into_turn
        return np.where(into_turn < self.transition, -into_turn ** 2 / (2 * self.transition * self.radius),
                        np.where(remaining < self.transition,
                                 -math.pi / 2 + remaining ** 2 / (2 * self.transition * self.radius),
                                 -(into_turn - self.transition / 2) / self.radius))

    def road_point(self, station, lateral, height=0.):
        along = float(np.clip(station, 0, self.length))
        x, y = (np.interp(along, self.stations, axis) for axis in self.axles.T)
        yaw = float(self.heading_at(along))
        c, s = math.cos(yaw), math.sin(yaw)
        extension = station - along
        return float(x + extension * c - lateral * s), float(y + extension * s + lateral * c), height

    def phase(self, station):
        if station < self.curve_start:
            return "approach"
        if station < self.curve_end:
            return "turn"
        return "exit"
