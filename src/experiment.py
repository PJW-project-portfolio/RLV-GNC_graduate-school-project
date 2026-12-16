"""Run with python -m src.experiment from the repository root."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .guidance import Guidance
from .servo import RATE, TAU
from .model import CASES, CONTROLLERS, simulate

OUT = Path("outputs")
COLORS = ("#3264aa", "#bf4923", "#07806d", "#7536ad", "#bc2863")


def chart(name, ylabel, series, steps=False):
    fig, ax = plt.subplots(figsize=(7.2, 2.34), layout="constrained")
    for t, y, label, color, style in series:
        ax.plot(t, y, label=label, color=color, ls=style, lw=1.7,
                drawstyle="steps-post" if steps else "default")
    ax.set(xlabel="Time (s)", ylabel=ylabel, xlim=(0, t[-1] if name == "state" else (18 if name in ("actuator", "limited", "gimbal_comparison") else 6)))
    ax.spines[["right", "top"]].set_visible(False)
    ax.grid(alpha=.2)
    ax.legend(frameon=False, loc="lower center", bbox_to_anchor=(.5, 1), ncol=3, fontsize=8)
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
            demand = (np.clip(r.command, -case.limit, case.limit) - r.actual[:-1]) / TAU
            rows.append(dict(case=case.name, controller=r.controller, **r.metrics(),
                             peak_requested_dps=np.degrees(max(abs(demand))),
                             peak_actual_dps=np.degrees(min(RATE, max(abs(demand)))),
                             over_rate_steps=np.count_nonzero(abs(demand) > RATE + 1e-8)))
            errors.append((r.t, r.error, r.controller, color, "--" if r is runs[1] or r is runs[4] else "-"))
            states.append((r.t, np.rad2deg(r.theta), r.controller, color, "-"))
        chart(case.name, "Tracking error (deg)", errors)
        if case.name == "nominal":
            fig, axes = plt.subplots(2, 1, figsize=(7.2, 4.2), sharex=True, layout="constrained")
            for run, color, label in zip(runs[-2:], COLORS[-2:], ["Angle only", "Angle + rate"]):
                axes[0].step(run.t[:-1], np.degrees(run.command), where="post",
                             color=color, label=label + " request")
                axes[0].plot(run.t, np.degrees(run.actual), "--", color=color, label=label + " actual")
                axes[1].step(run.t[:-1], np.degrees(np.diff(run.actual)/np.diff(run.t)),
                             where="post", color=color, label=label)
            axes[0].set(ylabel="Gimbal (deg)", xlim=(0, .6))
            axes[1].set(ylabel="Mean rate (deg/s)", xlabel="Time (s)")
            axes[1].axhline(-20, color="0.3", ls=":", lw=1)
            for ax in axes:
                ax.grid(alpha=.18)
                ax.legend(fontsize=8, ncol=2, frameon=False, loc="lower center", bbox_to_anchor=(.5, 1))
            fig.savefig(OUT / "mpc_rate.png", dpi=160)
            plt.close(fig)
            r = runs[0]
            chart("state", "Tilt (deg)", states + [
                (r.t, np.rad2deg(r.target), "Reference", "#222d39", "--")])
        if case.name == "limited":
            chart("gimbal_comparison", "Actual gimbal (deg)", [
                (r.t, np.rad2deg(r.actual), r.controller, color, style)
                for r, color, style in zip(runs[2:], COLORS[2:], (":", "-", "--"))])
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
