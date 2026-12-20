"""Extract the drag-on ZEM/ZEV history from a local rocket-guidance checkout."""
from pathlib import Path
import sys

import numpy as np


def export(root):
    sys.path[:0] = [str(root), str(root / "simulator")]
    from guidance import landing_3dof as model
    from guidance.zem_zev import zem_zev

    def command(t, r, v, m, drag):
        return zem_zev(r, v, m, model.R_F, model.V_F, model.T_F - t, model.G,
                       model.T_MIN, model.T_MAX, drag)[0]

    t, r, v, mass, thrust = model.fly(command, model.CA_S, history=True)
    print("Terminal residuals (m, m/s):", np.linalg.norm(r[-1]-model.R_F),
          np.linalg.norm(v[-1]-model.V_F))
    np.savetxt("data/trajectory.csv", np.column_stack((t, r, v)), delimiter=",",
               header="time_s,east_m,north_m,up_m,ve_mps,vn_mps,vu_mps", comments="", fmt="%.10f")
    np.savetxt("data/zem_zev.csv", np.column_stack((t, thrust, mass)), delimiter=",",
               header="time_s,east_N,north_N,up_N,mass_kg", comments="", fmt="%.10f")


if __name__ == "__main__":
    export(Path(sys.argv[1]).resolve())
