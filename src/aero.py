"""Pitch projection of Team 3 landing_burn loads, in SI and radians."""
import json
from math import acos, asin, cos, hypot, pi, sin
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parents[1] / "data"


class PitchAero:
    """Calm air. Body x points up at zero pitch, y north, z west."""

    def __init__(self, guidance, data=DATA):
        t, _, _, h, ve, vn, vu = np.loadtxt(data / "trajectory.csv", delimiter=",", skiprows=1).T
        ta, ha, rho, sound = np.loadtxt(data / "atmosphere.csv", delimiter=",", skiprows=1).T
        if not (np.array_equal(t, guidance.time) and np.array_equal(t, ta)
                and np.array_equal(h, ha)):
            raise ValueError("Regenerate matching guidance, trajectory and atmosphere")
        self.time = t
        self.columns = (ve, vn, vu, rho, sound, guidance.arm, guidance.inertia)
        self.params = json.loads((data / "aero.json").read_text())

    def sample(self, times):
        return np.column_stack([np.interp(times, self.time, c) for c in self.columns])

    def moments(self, air, theta, rate):
        """Return body potential, crossflow, neutral fins and damping My [N m]."""
        ve, vn, vu, rho, sound, cg, _ = air
        speed = hypot(ve, vn, vu)
        if speed < 1e-3 or rho <= 0:
            return np.zeros(4)
        p = self.params
        length, area = p["length"], p["area"]
        vx = ve*sin(theta) + vu*cos(theta)
        vz = -ve*cos(theta) + vu*sin(theta)
        lateral = hypot(vn, vz)
        alpha = acos(np.clip(vx/speed, -1., 1.))
        mach = speed / sound
        pressure = .5*rho*speed**2
        # My = -(x_cp - x_cg) Fz. The leading end is the base in tail-first flight.
        scale = pressure*area*vz/lateral if lateral > 1e-3 else 0.
        cp = 0. if vx < 0 else length - .5*p["nose"]
        potential = scale*(cp-cg)*abs(sin(2*alpha))*cos(min(alpha, pi-alpha)/2)
        cdc = np.interp(mach*sin(alpha), *p["cdc"])
        crossflow = scale*(length/2-cg)*p["eta"]*cdc*length*p["diameter"]/area*sin(alpha)**2
        # The two opposite neutral pitch fins contribute equally.
        phi = np.clip(asin(np.clip(vz/speed, -1., 1.)), -p["incidence"], p["incidence"])
        fins = 2*pressure*p["fin_area"]*(p["fin_x"]-cg)*np.interp(mach, *p["fin_cn"])*phi
        # Radial arms cancel, but fin drag still has an axial moment arm.
        fins += 4*pressure*p["fin_area"]*(p["fin_x"]-cg)*np.interp(mach, p["fin_cn"][0], p["fin_ca"])*vz/speed
        damping = pressure*area*length**2*p["cmq"]*rate/(2*speed)
        return np.array([potential, crossflow, fins, damping])
