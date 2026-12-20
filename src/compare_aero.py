"""Paired Project 4 experiment. Run python -m src.compare_aero."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .aero import PitchAero
from .guidance import Guidance
from .model import CASES, simulate

OUT = Path("outputs/aero")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    g = Guidance()
    aero = PitchAero(g)
    ignition = aero.moments(aero.sample([0])[0], g.angle[0], 0.)
    print("Ignition moments [N m]:", ignition, "total", ignition.sum())
    rows = []
    fig, axes = plt.subplots(3, 1, figsize=(9, 7.1), layout="constrained")
    for i, case in enumerate(CASES):
        for method in ("Fixed PD", "LQR"):
            for enabled in (False, True):
                r = simulate(case, method, guidance=g, aero=aero if enabled else None)
                metrics = r.metrics()
                fine = simulate(case, method, .005, g, control_dt=.01,
                                aero=aero if enabled else None)
                change = abs(fine.metrics()["rms_deg"]/metrics["rms_deg"] - 1)
                rows.append(dict(case=case.name, controller=method, aero=int(enabled),
                                 **metrics, peak_s=r.t[abs(r.error).argmax()],
                                 final_abs_deg=abs(r.error[-1]), refinement_pct=100*change))
                print(case.name, method, enabled, metrics["rms_deg"], metrics["sat_s"],
                      "refinement %", change*100)
                if enabled:
                    tm = (r.t[1:]+r.t[:-1])/2
                    inertia = aero.sample(tm)[:, -1]*case.inertia_ratio
                    total = r.aero_moments.sum(axis=1)
                    tvc = np.diff(r.rate)/np.diff(r.t)*inertia - total
                    np.savetxt(OUT / f"{case.name}_{method.replace(' ', '_')}.csv",
                               np.column_stack([tm, r.aero_moments, total, tvc]), delimiter=",",
                               header="mid_s,potential_Nm,crossflow_Nm,fins_Nm,damping_Nm,aero_Nm,tvc_Nm",
                               comments="")
                if i == 0:
                    pd = method == "Fixed PD"
                    color = ("#106390" if pd else "#d75d1b") if enabled else ("#667781" if pd else "#794bab")
                    style = "-" if pd else "--"
                    label = method + (" + aero" if enabled else " / TVC only")
                    axes[0].plot(r.t, r.error, style, color=color, label=label, lw=2)
                    if enabled:
                        axes[1].plot(r.t, np.degrees(r.actual), style, color=color, label=method, lw=2)
                        if pd:
                            bound = g.authority(tm)*inertia*np.sin(case.limit)
                            axes[2].fill_between(tm, -bound/1e6, bound/1e6, color="#bfd6df",
                                                 label="Available TVC range")
                            axes[2].plot(tm, total/1e6, color="#106390", label="Aerodynamic moment")
                            axes[2].plot(tm, tvc/1e6, "--", color="#d75d1b", label="TVC moment")
    for ax, title, unit in zip(axes, ["Nominal pitch error", "Actual gimbal with aerodynamics",
                                       "Pitch moments with aerodynamics  /  Fixed PD"],
                               ["Reference − actual (°)", "Gimbal (°)", "Moment (MN m)"]):
        ax.set(xlim=(0, g.duration), ylabel=unit)
        ax.set_title(title, loc="left", weight="bold", fontsize=11)
        ax.grid(alpha=.18)
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(frameon=False, loc="best", fontsize=9, ncol=2)
    axes[2].set_xlabel("Time from ignition (s)")
    fig.savefig(OUT/"pitch.png", dpi=160)
    plt.close(fig)
    with (OUT/"comparison.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
