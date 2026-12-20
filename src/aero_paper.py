"""Rebuild only the aerodynamic edition's figures, metrics and table."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .aero import PitchAero
from .guidance import Guidance
from .model import CASES, simulate

OUT = Path("reports/aero")
BLUE, RED, INK = "#0b6092", "#c0491b", "#233344"


def save(fig, name):
    for ax in fig.axes:
        ax.grid(alpha=.22)
        ax.spines[["right", "top"]].set_visible(False)
        ax.set_xlim(left=0)
    fig.savefig(OUT / "figures" / (name + ".pdf"))
    plt.close(fig)


def main():
    plt.rcParams.update({"font.size": 9, "pdf.fonttype": 42, "legend.frameon": False})
    (OUT / "figures").mkdir(parents=True, exist_ok=True)
    g = Guidance()
    aero = PitchAero(g)
    runs, rows, table = {}, [], []
    for i, case in enumerate(CASES):
        if i:
            table.append(r"\midrule")
        for c in ("Fixed PD", "LQR"):
            for on in (0, 1):
                r = simulate(case, c, guidance=g, aero=aero if on else None)
                runs[i, c, on] = r
                m = r.metrics()
                rows.append(dict(case=case.name, controller=c, aero=on, **m,
                                 peak_s=r.t[abs(r.error).argmax()], final_abs_deg=abs(r.error[-1])))
                title = ["Nominal", "Limited", r"$1.3I_0$"][i] if c == "Fixed PD" and not on else ""
                table.append(" & ".join([title, c, "On" if on else "Off", f"{m['rms_deg']:.4f}",
                    f"{m['peak_deg']:.3f}", f"{m['actuator_deg']:.2f}", f"{m['sat_s']:.2f}",
                    f"{100*m['sat_fraction']:.2f}"]) + r" \\")
    (OUT/"table.tex").write_text("\n".join(table)+"\n")
    with (OUT/"metrics.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    fig, (top, bot) = plt.subplots(2, 1, sharex=True, figsize=(6.45, 3.05), layout="constrained")
    top.plot(r.t, np.degrees(r.target), ":", color=INK, lw=2, label="Reference")
    for ax, i in [(top, 0), (bot, 0)]:
        for on in (0, 1):
            for c in ("Fixed PD", "LQR"):
                r = runs[i, c, on]
                if ax is top and not on:
                    continue
                color = (BLUE if c=="Fixed PD" else RED) if on else ("#65737e" if c=="Fixed PD" else "#8539a0")
                ax.plot(r.t, np.degrees(r.theta) if ax is top else r.error,
                        "-" if c=="Fixed PD" else "--", color=color, lw=1.6,
                        label=c+(" on" if on else " off"))
        ax.legend(ncol=2, loc="upper right", fontsize=8)
    top.set(ylabel="Pitch (deg)", xlim=(0, g.duration))
    bot.set(ylabel="Error (deg)", xlabel="Time from ignition (s)")
    save(fig, "nominal")

    fig, axes = plt.subplots(1, 2, figsize=(6.45, 2.03), layout="constrained")
    for ax, c in zip(axes, ("Fixed PD", "LQR")):
        r = runs[0, c, 1]
        ax.step(r.t[:-1], np.degrees(r.command), where="post", label="Request", color=BLUE)
        ax.plot(r.t, np.degrees(r.actual), "--", label="Actual", color=RED)
        ax.set(xlim=(0, 21), xlabel="Time (s)", title=c)
        ax.legend(fontsize=8)
        print(c, "peak request", np.max(abs(np.degrees(r.command))))
    axes[0].set_ylabel("Gimbal (deg)")
    save(fig, "command")

    fig, axes = plt.subplots(1, 2, figsize=(6.45, 2.16), sharey=True, layout="constrained")
    for i, ax, title in zip((1,2), axes, ("Travel limited to ±1.5°", "Inertia increased by 30%")):
        for on in (0,1):
            for c in ("Fixed PD", "LQR"):
                r = runs[i,c,on]
                ax.plot(r.t, r.error, "-" if c=="Fixed PD" else "--",
                        color=(BLUE if c=="Fixed PD" else RED) if on else ("#65737e" if c=="Fixed PD" else "#8539a0"),
                        label=c+(" on" if on else " off"))
        ax.set(xlim=(0, g.duration), xlabel="Time (s)", title=title)
        ax.legend(fontsize=7.5, loc="upper right")
    axes[0].set_ylabel("Pitch error (deg)")
    save(fig, "tests")

    fig, axes = plt.subplots(1, 2, figsize=(6.45, 2.13), layout="constrained")
    r = runs[0,"Fixed PD",1]
    tm = (r.t[:-1]+r.t[1:])/2
    inertia = aero.sample(tm)[:,-1]
    total = r.aero_moments.sum(axis=1)
    tvc = np.diff(r.rate)/np.diff(r.t)*inertia-total
    limit = inertia*g.authority(tm)*np.sin(r.case.limit)
    for ax, end, ylim in zip(axes, (4, g.duration), ((-8.6, 2.6), (-1.1, 1.1))):
        ax.fill_between(tm, -limit/1e6, limit/1e6, color="#cbdfe9", label="TVC range")
        ax.plot(tm,total/1e6,color=BLUE,label="Aero")
        ax.plot(tm,tvc/1e6,"--",color=RED,label="TVC")
        ax.set(xlim=(0,end),ylim=ylim,xlabel="Time (s)")
    axes[0].set_ylabel("Moment (MN m)")
    axes[0].legend(loc="lower right",fontsize=8)
    save(fig, "moments")


if __name__ == "__main__":
    main()
