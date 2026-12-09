"""
Draw the three filter-simulation figures for Appendix B.5, styled to match
the other simulation plots in the report.

Steps:
  1. pip install matplotlib          (one time)
  2. python run_sim.py               (writes traces.json next to this file)
  3. python make_figures.py          (writes the three PNG files below)
"""
import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
TRACES = os.path.join(HERE, "traces.json")
G = 9.80665
DEADBAND = 0.25   # m/s^2, from the firmware

if not os.path.exists(TRACES):
    raise SystemExit("traces.json not found - run 'python run_sim.py' first")
T = json.load(open(TRACES))

plt.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 10,
    "axes.titlesize": 11,
    "axes.labelsize": 10,
    "legend.fontsize": 9,
    "axes.grid": True,
    "grid.color": "#d9d9d9",
    "grid.linewidth": 0.8,
    "axes.axisbelow": True,
})

BLUE = "#1f77b4"      # filter output
ORANGE = "#d95f02"    # uncorrected reading
TRUE = "#555555"      # true acceleration
RED = "#d62728"       # deadband limits


def new_axes(title):
    fig, ax = plt.subplots(figsize=(9, 4.2))
    ax.set_title(title)
    ax.set_xlabel("Time from start of test (s)")
    ax.set_ylabel("Forward acceleration (m/s²)")
    return fig, ax


def deadband(ax):
    ax.axhline(DEADBAND, color=RED, lw=1.1, ls="--", label="±0.25 m/s² display deadband")
    ax.axhline(-DEADBAND, color=RED, lw=1.1, ls="--")


def save(fig, ax, name, loc):
    ax.legend(loc=loc, framealpha=1.0, edgecolor="#cccccc")
    fig.tight_layout()
    path = os.path.join(HERE, name)
    fig.savefig(path, dpi=200, facecolor="white")
    plt.close(fig)
    print("Saved", path)


# Figure 1: 20 degree tilt, no motion
r = T["tilt20_trace"]
t = [x["t"] for x in r]
fig, ax = new_axes("Simulated filter response to a 20° tilt with no motion")
ax.plot(t, [G * math.sin(math.radians(x["theta"])) for x in r], color=ORANGE, lw=1.8,
        ls="--", marker="s", markersize=4, markevery=25, label="Without tilt correction (g·sin θ)")
ax.plot(t, [x["a_est"] for x in r], color=BLUE, lw=1.8, marker="o", markersize=4,
        markevery=25, label="Filter output")
ax.plot(t, [0.0] * len(t), color=TRUE, lw=1.4, ls=":", label="True acceleration")
deadband(ax)
ax.set_xlim(0, t[-1])
ax.set_ylim(-0.5, 4.0)
save(fig, ax, "Figure_28_tilt_test.png", "upper right")

# Figure 2: 3 m/s^2 burst for 2 s with vibration
r = T["burst3_trace"]
t = [x["t"] for x in r]
fig, ax = new_axes("Simulated filter response to a 3 m/s² acceleration lasting 2 s")
ax.plot(t, [x["a_true"] for x in r], color=TRUE, lw=1.4, ls=":", label="True acceleration")
ax.plot(t, [x["a_est"] for x in r], color=BLUE, lw=1.8, label="Filter output")
deadband(ax)
ax.set_xlim(0, 4)
ax.set_ylim(-1.0, 4.0)
save(fig, ax, "Figure_29_acceleration_burst.png", "upper right")

# Figure 3: first 30 s of drive-cycle run 1
r = [x for x in T["drive_trace"] if x["t"] <= 30]
t = [x["t"] for x in r]
fig, ax = new_axes("Simulated drive cycle with an uncalibrated gyroscope offset (first 30 s)")
ax.plot(t, [x["a_true"] for x in r], color=TRUE, lw=1.4, ls=":", label="True acceleration")
ax.plot(t, [x["a_est"] for x in r], color=BLUE, lw=1.4, label="Filter output")
deadband(ax)
ax.set_xlim(0, 30)
ax.set_ylim(-5.0, 5.5)
save(fig, ax, "Figure_30_drive_cycle.png", "upper right")
