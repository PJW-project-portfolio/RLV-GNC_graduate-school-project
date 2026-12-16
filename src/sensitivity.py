"""One-factor checks of the two fixed designs on the same recorded burn."""
import csv
from copy import copy
from pathlib import Path
from unittest.mock import patch

import numpy as np

from . import model, optimal
from .guidance import Guidance


def main():
    g = Guidance()
    mean = np.trapezoid(g.coefficient, g.time) / g.duration
    print("b min / time average / max:", g.coefficient.min(), mean, g.design)
    rows = []
    for method in ("Fixed PD", "LQR"):
        variants = [("baseline", None), ("b", mean), ("b", g.coefficient.min())]
        if method == "Fixed PD":
            variants += [("wn", 2), ("wn", 4), ("zeta", .6), ("zeta", 1.)]
        else:
            variants += [("pitch", 50), ("pitch", 200), ("rate", 8), ("rate", 32),
                         ("gimbal", 1), ("R", .5), ("R", 2)]
        for key, value in variants:
            cfg = {key: value}
            design = copy(g)
            design.design = cfg.get("b", g.design)
            # Dividing the whole cost by R preserves the minimizer.
            q = np.diag([cfg.get(k, v) for k, v in zip(("pitch", "rate", "gimbal"),
                                                        optimal.Q.diagonal())]) / cfg.get("R", 1.)
            with patch.object(model, "WN", cfg.get("wn", model.WN)), \
                 patch.object(model, "ZETA", cfg.get("zeta", model.ZETA)), \
                 patch.object(optimal, "Q", q):
                for case in model.CASES:
                    r = model.simulate(case, method, guidance=design)
                    rows.append(dict(controller=method, varied=key, value=value, case=case.name,
                                     **r.metrics(), request_deg=np.degrees(max(abs(r.command)))))
            print(method, key, value, *(round(float(r["rms_deg"]), 5) for r in rows[-3:]),
                  round(float(rows[-3]["request_deg"]), 2), round(float(rows[-3]["sat_s"]), 2))
    out = Path("outputs/paper")
    out.mkdir(parents=True, exist_ok=True)
    with (out / "sensitivity.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
