"""Map Project 3 ENU thrust to a single-axis attitude reference."""
from pathlib import Path

import numpy as np


class Guidance:
    def __init__(self, path=Path(__file__).resolve().parents[1] / "data/zem_zev.csv"):
        self.time, east, north, up, self.mass = np.loadtxt(path, delimiter=",", skiprows=1).T
        if (self.time[0] != 0 or not np.all(np.diff(self.time) > 0)
                or not np.all(up > 0)):
            raise ValueError("Expected increasing burn time and positive vertical thrust")
        self.duration = self.time[-1]
        self.angle = np.unwrap(np.arctan2(east, up))
        self.thrust = np.linalg.norm([east, north, up], axis=0)
        time, mass, self.arm, self.inertia = np.loadtxt(
            Path(path).with_name("team3.csv"), delimiter=",", skiprows=1).T
        if not (np.array_equal(time, self.time) and np.array_equal(mass, self.mass)):
            raise ValueError("Regenerate Team 3 properties for this guidance history")
        self.coefficient = self.thrust * self.arm / self.inertia
        self.design = self.coefficient.max()

    def reference(self, t):
        angle = np.interp(t, self.time, self.angle)
        # The last record repeats the final held command.
        slopes = np.diff(self.angle) / np.diff(self.time)
        indices = np.searchsorted(self.time, t, side="right") - 1
        return angle, slopes[np.clip(indices, 0, len(slopes)-1)]

    def authority(self, t):
        return np.interp(t, self.time, self.coefficient)
