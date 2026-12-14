"""Planar landing-burn attitude experiment. SI units and radians throughout."""
from dataclasses import dataclass
from math import radians, sin

import numpy as np


@dataclass(frozen=True)
class Case:
    name: str
    limit: float = radians(6)
    inertia_ratio: float = 1.0


CASES = (Case("nominal"), Case("limited", limit=radians(1.5)),
         Case("uncertain", inertia_ratio=1.3))
CONTROLLERS = ("Fixed PD", "Scheduled PD")
DURATION = 12
WN, ZETA = 3.0, 0.8


def reference(t):
    """Tilt from vertical and rate, with smooth endpoint acceleration."""
    s = np.clip((t - 2) / 4, 0, 1)
    angle = radians(12)
    return (angle * (1 - s**3 * (10 - 15*s + 6*s*s)),
            -angle * 30*s**2 * (1-s)**2 / 4)


def authority(t):
    # Nominal thrust times moment arm divided by design inertia.
    return 3.0 - 1.8 * np.minimum(t / 6, 1)


@dataclass
class Run:
    t: np.ndarray
    target: np.ndarray
    theta: np.ndarray
    rate: np.ndarray
    command: np.ndarray
    actual: np.ndarray
    case: Case
    controller: str

    @property
    def error(self):
        return np.rad2deg(self.target - self.theta)

    def metrics(self):
        e = self.error
        saturated = np.abs(self.command) >= self.case.limit
        seconds = np.diff(self.t) @ saturated
        return dict(rms_deg=np.sqrt(np.trapezoid(e**2, self.t) / DURATION),
                    peak_deg=np.max(np.abs(e)),
                    actuator_deg=np.rad2deg(np.max(np.abs(self.actual))),
                    sat_s=seconds, sat_fraction=seconds / DURATION)


def simulate(case, controller, dt=0.01):
    if controller not in CONTROLLERS or dt <= 0 or case.inertia_ratio <= 0 or case.limit <= 0:
        raise ValueError("Invalid experiment settings")
    n = round(DURATION / dt)
    if abs(n * dt - DURATION) > 1e-10:
        raise ValueError("Use a step that divides the burn duration")
    t = np.linspace(0, DURATION, n + 1)
    target, target_rate = reference(t)
    theta, rate = np.empty_like(t), np.empty_like(t)
    theta[0], rate[0] = target[0], target_rate[0]
    command = np.empty(n)
    actual = np.empty(n)
    design = authority(t[:-1]) if controller == CONTROLLERS[1] else np.full(n, authority(0))
    # Freeze thrust at each interval midpoint. Inertia error affects only the plant.
    plant = authority(t[:-1] + dt / 2) / case.inertia_ratio
    for k in range(n):
        feedback = WN**2 * (target[k] - theta[k]) + 2*ZETA*WN * (target_rate[k] - rate[k])
        command[k] = feedback / design[k]
        actual[k] = min(case.limit, max(-case.limit, command[k]))
        acc = plant[k] * sin(actual[k])
        theta[k+1] = theta[k] + dt * rate[k] + 0.5 * dt**2 * acc
        rate[k+1] = rate[k] + dt * acc
    return Run(t, target, theta, rate, command, actual, case, controller)
