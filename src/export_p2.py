"""Evaluate Team 3 vehicle properties at Project 3 masses in a separate process."""
import hashlib
from pathlib import Path
import sys

import numpy as np

from .servo import advance

SHA256 = "93831d6a465faa012f66244219129ebd2ccd209aea634a2e4223216ab577ce74"


def export(archive):
    with archive.open("rb") as stream:
        if hashlib.file_digest(stream, "sha256").hexdigest() != SHA256:
            raise ValueError("Expected the original Project 2 Team 3 ZIP")
    sys.path.insert(0, str(archive))
    import actuators
    import dynamics
    import vehicle

    # Cross-check the reduced servo at both limits, including reversals.
    for limit in np.radians([6, 1.5]):
        params = actuators.GimbalParameters(angle_max=limit)
        for dt in (.005, .01, .07, .31):
            for x in np.linspace(-limit, limit, 9):
                for u in np.linspace(-2*limit, 2*limit, 13):
                    expected = actuators.update_gimbal([x, 0], [u, 0], dt, params)[0]
                    np.testing.assert_allclose(advance(x, u, limit, dt), expected, atol=1e-14, rtol=0)

    t, mass = np.loadtxt("data/zem_zev.csv", delimiter=",", skiprows=1, usecols=(0, 4)).T
    arm = vehicle.cg_x("booster", mass)
    inertia = [dynamics.inertia_diagonal("landing_burn", m)[1] for m in mass]
    np.savetxt("data/team3.csv", np.column_stack((t, mass, arm, inertia)), delimiter=",",
               header="time_s,mass_kg,arm_m,Iyy_kg_m2", comments="", fmt="%.10f")


if __name__ == "__main__":
    export(Path(sys.argv[1]).resolve())
