"""Extract Team 3 inputs and check the reduced moment against its 3-D routine."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

from .aero import DATA, PitchAero
from .export_p2 import SHA256
from .guidance import Guidance


def export(archive):
    with archive.open("rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != SHA256:
            raise ValueError("Expected the original Team 3 archive")
    sys.path.insert(0, str(archive))
    import aerodynamics as a
    import environment
    import vehicle as v

    assert v.MODE_CONFIG["landing_burn"]["fins_deployed"]
    g = v.CONFIGS["booster"]
    params = dict(length=g["length"], nose=g["nose_len"], area=v.S_REF, diameter=v.DIAMETER,
                  cmq=a.CM_Q, eta=np.interp(g["length"]/v.DIAMETER, a._ETA_LD, a._ETA),
                  cdc=[a._CDC_MC.tolist(), a._CDC.tolist()], fin_area=v.GRID_FIN_AREA,
                  fin_x=v.GRID_FIN_X, incidence=v.GRID_FIN_MAX_INCIDENCE,
                  fin_ca=a._GF_CA.tolist(), fin_cn=[a._GF_M.tolist(), a._GF_CN_ALPHA.tolist()])
    (DATA/"aero.json").write_text(json.dumps(params, indent=2) + "\n")
    t, h = np.loadtxt(DATA/"trajectory.csv", delimiter=",", skiprows=1, usecols=(0, 3)).T
    rho, _, _, sound = np.array([environment.atmosphere(z) for z in h]).T
    np.savetxt(DATA/"atmosphere.csv", np.column_stack((t, h, rho, sound)), delimiter=",",
               header="time_s,up_m,rho_kg_m3,sound_mps", comments="", fmt="%.17g")
    guide = Guidance()
    aero = PitchAero(guide)
    air = aero.sample(t)
    errors = []
    for i in range(0, len(t), 16):
        velocity = air[i, :3]
        speed = np.linalg.norm(velocity)
        env = dict(V_air=speed, qbar=.5*rho[i]*speed**2, mach=speed/sound[i], v_air_ecef=velocity)
        for theta in np.radians([-40., -5., 0., 24., 60., 160.]):
            for rate in (-.2, 0., .2):
                # Body-to-ENU is a rotation about north by theta - pi/2.
                half = (theta-np.pi/2)/2
                state = np.zeros(14)
                state[6:10] = [np.cos(half), 0., np.sin(half), 0.]
                state[11], state[13] = rate, guide.mass[i]
                _, moment = a.aerodynamics(state, env, "landing_burn")
                errors.append(abs(moment[1] - aero.moments(air[i], theta, rate).sum()))
    print(len(errors), "checks, maximum absolute discrepancy [N m]", max(errors))
    np.testing.assert_allclose(errors, 0., atol=.0001)


if __name__ == "__main__":
    export(Path(sys.argv[1]).resolve())
