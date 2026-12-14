"""Run with python -m src.experiment from the repository root."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .guidance import Guidance
from .model import CASES, CONTROLLERS, simulate

OUT = Path("outputs")
COLORS = ("#3264aa", "#bf4923")


def chart(name, ylabel, series, steps=False):
    fig, ax = plt.subplots(figsize=(7.2, 2.34), layout="constrained")
    for t, y, label, color, style in series:
        ax.plot(t, y, label=label, color=color, ls=style, lw=1.7,
                drawstyle="steps-post" if steps else "default")
    ax.set(xlabel="Time (s)", ylabel=ylabel, xlim=(0, t[-1] if name == "state" else (18 if name in ("actuator", "limited") else 6)))
    ax.spines[["right", "top"]].set_visible(False)
    ax.grid(alpha=.2)
    ax.legend(frameon=False, loc="lower center", bbox_to_anchor=(.5, 1), ncol=3)
    fig.savefig(OUT / (name + ".png"), dpi=200)
    plt.close(fig)


def main():
    OUT.mkdir(exist_ok=True)
    guidance = Guidance()
    rows = []
    for case in CASES:
        runs = [simulate(case, method, guidance=guidance) for method in CONTROLLERS]
        errors, states = [], []
        for r, color in zip(runs, COLORS):
            rows.append(dict(case=case.name, controller=r.controller, **r.metrics()))
            errors.append((r.t, r.error, r.controller, color, "--" if r is runs[1] else "-"))
            states.append((r.t, np.rad2deg(r.theta), r.controller, color, "-"))
        chart(case.name, "Tracking error (deg)", errors)
        if case.name == "nominal":
            r = runs[0]
            chart("state", "Tilt (deg)", states + [
                (r.t, np.rad2deg(r.target), "Reference", "#222d39", "--")])
        if case.name == "limited":
            r = runs[1]
            chart("actuator", "Gimbal (deg)", [
                (r.t, np.rad2deg(u), label, color, "-")
                for u, label, color in [(np.r_[r.command, r.command[-1]], "Scheduled PD request", "#657991"),
                                       (r.actual, "Applied", COLORS[1])]], steps=True)
    with (OUT / "metrics.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
