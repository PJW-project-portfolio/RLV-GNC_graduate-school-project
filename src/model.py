"""Planar landing-burn attitude experiment. SI units and radians throughout."""
from dataclasses import dataclass
from math import radians, sin

import numpy as np

from .optimal import AngleMPC, LQR, MPC
from .servo import advance


@dataclass(frozen=True)
class Case:
    name: str
    limit: float = radians(6)
    inertia_ratio: float = 1.0


CASES = (Case("nominal"), Case("limited", limit=radians(1.5)),
         Case("uncertain", inertia_ratio=1.3))
PD_CONTROLLERS = ("Fixed PD", "Scheduled PD")
CONTROLLERS = PD_CONTROLLERS + ("LQR", "MPC angle", "MPC")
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
    aero_moments: np.ndarray | None = None

    @property
    def error(self):
        return np.rad2deg(self.target - self.theta)

    def metrics(self):
        e = self.error
        saturated = np.abs(self.command) >= self.case.limit - 1e-9
        seconds = np.diff(self.t) @ saturated
        return dict(rms_deg=np.sqrt(np.trapezoid(e**2, self.t) / self.t[-1]),
                    peak_deg=np.max(np.abs(e)),
                    actuator_deg=np.rad2deg(np.max(np.abs(self.actual))),
                    sat_s=seconds, sat_fraction=seconds / self.t[-1])


def simulate(case, controller, dt=0.01, guidance=None, *, control_dt=None, aero=None):
    duration = DURATION if guidance is None else guidance.duration
    ref = reference if guidance is None else guidance.reference
    gain = authority if guidance is None else guidance.authority
    fixed = authority(0) if guidance is None else guidance.design
    if controller not in CONTROLLERS or dt <= 0 or case.inertia_ratio <= 0 or case.limit <= 0:
        raise ValueError("Invalid experiment settings")
    control_dt = dt if control_dt is None else control_dt
    stride = round(control_dt / dt)
    if stride < 1 or abs(stride * dt - control_dt) > 1e-10:
        raise ValueError("Control period must be a positive multiple of dt")
    n = round(duration / dt)
    if abs(n * dt - duration) > 1e-10:
        raise ValueError("Use a step that divides the burn duration")
    t = np.linspace(0, duration, n + 1)
    target, target_rate = ref(t)
    theta, rate = np.empty_like(t), np.empty_like(t)
    theta[0], rate[0] = target[0], 0.0
    command = np.empty(n)
    actual = np.zeros(n + 1)
    regulator = None
    if controller == "LQR":
        regulator = LQR(fixed, control_dt, guidance is not None)
    elif controller in ("MPC angle", "MPC"):
        cls = MPC if controller == "MPC" else AngleMPC
        regulator = cls(fixed, control_dt, case.limit, guidance is not None)
    design = gain(t[:-1]) if controller == "Scheduled PD" else np.full(n, fixed)
    # Freeze thrust at each interval midpoint. Inertia error affects only the plant.
    plant = gain(t[:-1] + dt / 2) / case.inertia_ratio
    loads = None
    if aero is not None:
        if guidance is None or not np.array_equal(guidance.time, aero.time):
            raise ValueError("Aerodynamics requires the matching recorded guidance")
        air = aero.sample(t[:-1] + dt/2)
        loads = np.empty((n, 4))
    for k in range(n):
        e, de = theta[k] - target[k], rate[k] - target_rate[k]
        if k % stride:
            command[k] = command[k-1]
        elif regulator is None:
            command[k] = -(WN**2 * e + 2*ZETA*WN * de) / design[k]
        else:
            command[k] = regulator.command(np.array([e, de, actual[k]]))
        if guidance is None:  # Legacy polynomial regression with ideal actuation
            mid = min(case.limit, max(-case.limit, command[k]))
            actual[k+1] = mid
        else:
            mid = advance(actual[k], command[k], case.limit, dt/2)
            actual[k+1] = advance(mid, command[k], case.limit, dt/2)
        acc = plant[k] * sin(mid)
        if aero is not None:
            # Predict the state at the same midpoint used by TVC.
            inertia = air[k, -1] * case.inertia_ratio
            initial = aero.moments(air[k], theta[k], rate[k]).sum() / inertia
            loads[k] = aero.moments(air[k], theta[k] + dt/2*rate[k],
                                    rate[k] + dt/2*(acc + initial))
            acc += loads[k].sum() / inertia
        theta[k+1] = theta[k] + dt * rate[k] + 0.5 * dt**2 * acc
        rate[k+1] = rate[k] + dt * acc
    return Run(t, target, theta, rate, command, actual, case, controller, loads)
