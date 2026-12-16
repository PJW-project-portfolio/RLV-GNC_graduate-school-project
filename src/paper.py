"""Generate the report's five figures, comparison table and source data."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .guidance import Guidance
from .model import CASES, simulate
from .optimal import Q, LQR

OUT = Path("outputs/paper")
BLUE, RED, INK = "#126285", "#c14c22", "#172f42"


def plot(name, series, ylabel, end, height=2.08):
    fig, ax = plt.subplots(figsize=(6.65, height), layout="constrained")
    for t, y, label, color, style in series:
        ax.plot(t, y, style, color=color, label=label, lw=1.65 if style == "-" else 1.45,
                drawstyle="steps-post" if label == "LQR request" else "default")
    ax.set(xlim=(0, end), ylabel=ylabel, xlabel="Time from ignition (s)")
    ax.legend(ncol=3, loc="lower center", bbox_to_anchor=(.5, .99), frameon=False)
    ax.grid(color="#dce5e9", linewidth=.6)
    ax.spines[["right", "top"]].set_visible(False)
    ax.spines[["bottom", "left"]].set_color("#8ca1aa")
    ax.tick_params(length=2)
    fig.savefig(OUT / (name + ".pdf"))
    plt.close(fig)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 9, "text.color": INK, "axes.labelcolor": INK,
                         "xtick.color": INK, "ytick.color": INK, "pdf.fonttype": 42})
    g = Guidance()
    rows, table = [], []
    for case, title, end in zip(CASES, ["Nominal", "Limited", "Inertia +30\\%"], [6, 18, 6]):
        errors, states = [], []
        for index, (method, color, style) in enumerate([("Fixed PD", BLUE, "-"), ("LQR", RED, "--")]):
            r = simulate(case, method, guidance=g)
            m = r.metrics()
            fine = simulate(case, method, dt=.005, guidance=g, control_dt=.01)
            change = abs(fine.metrics()["rms_deg"] / m["rms_deg"] - 1)
            print(f"{case.name} {method}: RMS change at 5 ms integration = {change:.4%}")
            rows.append(dict(case=case.name, controller=method, **m,
                             peak_request_deg=max(abs(np.degrees(r.command))),
                             applied_deg2_s=np.trapezoid(np.degrees(r.actual)**2, r.t)))
            errors.append((r.t, r.error, method, color, style))
            states.append((r.t, np.degrees(r.theta), method, color, style))
            if not index and table:
                table.append(r"\midrule")
            table.append(" & ".join([title if not index else "", method,
                f"{m['rms_deg']:.4f}", f"{m['peak_deg']:.3f}", f"{m['actuator_deg']:.3f}",
                f"{m['sat_s']:.2f}", f"{100*m['sat_fraction']:.2f}"]) + r" \\")
        plot(case.name, errors, "Pitch error (deg)", end, 1.93 if case.name == "uncertain" else 2.14)
        if case.name == "nominal":
            states.append((r.t, np.degrees(r.target), "Reference", INK, ":"))
            plot("state", states, "Pitch (deg)", r.t[-1], 2.22)
        if case.name == "limited":
            plot("actuator", [(r.t, np.degrees(np.r_[r.command, r.command[-1]]), "LQR request", BLUE, "-"),
                              (r.t, np.degrees(r.actual), "Actual gimbal", RED, "--")],
                 "Gimbal (deg)", end, 2.16)
    with (OUT / "metrics.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (OUT / "table.tex").write_text("\n".join(table) + "\n")
    print("LQR gain", LQR(g.design, .01).K)
    # Change the pitch weight only for the supplementary sensitivity check.
    original = Q[0, 0]
    try:
        for weight in (50, 100, 200):
            Q[0, 0] = weight
            r = simulate(CASES[0], "LQR", guidance=g)
            print(weight, r.metrics()["rms_deg"], max(abs(np.degrees(r.command))))
    finally:
        Q[0, 0] = original


if __name__ == "__main__":
    main()
