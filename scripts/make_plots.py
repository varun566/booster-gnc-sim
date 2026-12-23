"""Write the figures in results/plots/ from saved results.

  python scripts/make_plots.py      needs run_mission.py and both benchmark_pdg.py runs first
"""
import csv
import os
import sys

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gnc.constants import R_EARTH
from gnc.frames import rot_eci_to_ecef
from scripts.common import RESULTS, read_json

BLUE, ORANGE, INK, MUTED, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"
plt.rcParams.update({
    "font.size": 10, "text.color": INK, "axes.labelcolor": MUTED, "xtick.color": MUTED,
    "ytick.color": MUTED, "axes.edgecolor": GRID, "axes.grid": True, "grid.color": GRID,
    "axes.axisbelow": True,
    "axes.spines.top": False, "axes.spines.right": False, "axes.titlelocation": "left", "lines.linewidth": 2})
POWERED = {"ascent", "boostback", "entry burn", "landing burn"}


def save(fig: plt.Figure, name: str) -> None:
    out = os.path.join(RESULTS, "plots")
    os.makedirs(out, exist_ok=True)
    fig.tight_layout()
    fig.savefig(os.path.join(out, name), dpi=150)
    plt.close(fig)


def mission_profile(traj: dict, mission: dict) -> None:
    t, x, phase = traj["t"], traj["x"], traj["phase"]
    ecef = np.array([rot_eci_to_ecef(ti) @ s[:3] for ti, s in zip(t, x, strict=True)])
    r0 = ecef[0]
    east = np.cross([0.0, 0.0, 1.0], r0) / np.linalg.norm(np.cross([0.0, 0.0, 1.0], r0))
    # Ground distance from the pad, positive to the east.
    down = R_EARTH * np.arctan2(ecef @ east, ecef @ r0 / np.linalg.norm(r0)) / 1000.0
    alt = (np.linalg.norm(x[:, :3], axis=1) - R_EARTH) / 1000.0
    fig, ax = plt.subplots(figsize=(8, 5.5))
    start, seen = 0, set()
    for i in range(1, len(t) + 1):
        if i == len(t) or phase[i] != phase[start]:
            on = phase[start] in POWERED
            ax.plot(down[start:i], alt[start:i], color=ORANGE if on else BLUE,
                    label=None if on in seen else ("engines on" if on else "engines off"))
            seen.add(on)
            start = i
    offsets = {"MECO": (10, -12), "boostback cutoff": (10, 0), "apogee": (-18, 9),
               "entry burn start": (-10, -3), "entry burn cutoff": (-10, -3),
               "landing burn ignition": (-10, -3)}
    for e in mission["events"]:
        if e["event"] in offsets:
            k = int(np.argmin(np.abs(t - e["t_s"])))
            ax.plot(down[k], alt[k], "o", ms=8, color=INK, mec="white", mew=1.5, zorder=3)
            ax.annotate(f"{e['event']}, T+{e['t_s']:.0f} s", (down[k], alt[k]), xytext=offsets[e["event"]],
                        textcoords="offset points", fontsize=9,
                        ha="right" if offsets[e["event"]][0] == -10 else "left")
    ax.set(xlabel="ground distance from pad, east positive (km)", ylabel="altitude (km)",
           title="Nominal mission: liftoff to touchdown at the launch site", ylim=(0, None))
    ax.set_xlim(-24, down.max() * 1.45)
    ax.legend(frameon=False, loc="lower right")
    save(fig, "mission_profile.png")


def landing_burn(traj: dict) -> None:
    h = traj["landing"]
    thrust = np.linalg.norm(h[:, 8:11], axis=1)
    tilt = np.degrees(np.arccos(np.clip(h[:, 10] / np.maximum(thrust, 1.0), -1.0, 1.0)))
    fig, (a, b) = plt.subplots(2, 1, figsize=(8, 5.5), sharex=True)
    a.plot(h[:, 0], thrust / 1e6, color=BLUE)
    a.set(ylabel="thrust (MN)", title="Landing burn: thrust", ylim=(0, None))
    b.plot(h[:, 0], tilt, color=BLUE)
    b.axhline(25.0, color=MUTED, lw=1, ls="--")
    b.annotate("25 degree tilt limit", (h[-1, 0], 25.0), xytext=(0, -12), textcoords="offset points",
               ha="right", fontsize=9, color=MUTED)
    b.set(xlabel="time since ignition (s)", ylabel="tilt from vertical (deg)", title="Landing burn: tilt",
          ylim=(0, 28))
    save(fig, "landing_burn.png")


def touchdown_scatter(summary: dict) -> None:
    with open(os.path.join(RESULTS, "dispersion.csv")) as fh:
        xy = np.array([[float(r["x_m"]), float(r["y_m"])] for r in csv.DictReader(fh)])
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.add_patch(plt.Circle((0, 0), 1.0, fill=False, color=MUTED, ls="--", lw=1))
    ax.plot(xy[:, 0], xy[:, 1], "o", ms=5, color=BLUE, alpha=0.5, mec="none")
    ax.annotate("1 m circle", (0.72, 0.72), xytext=(4, 4), textcoords="offset points", fontsize=9,
                color=MUTED)
    lim = 1.15 * max(1.0, np.abs(xy).max())
    ax.set(xlabel="east of target (m)", ylabel="north of target (m)", xlim=(-lim, lim), ylim=(-lim, lim),
           aspect="equal", title=f"Touchdown points, {summary['cases']} dispersed landings")
    save(fig, "touchdown_scatter.png")


def solve_times(solve: dict) -> None:
    ms = np.array(solve["times_ms"])
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.hist(ms, bins=30, color=BLUE, edgecolor="white", linewidth=1.5)
    ax.axvline(solve["median_ms"], color=INK, lw=1, ls="--")
    ax.annotate(f"median {solve['median_ms']:.1f} ms", (solve["median_ms"], 1.0), xytext=(5, -12),
                xycoords=("data", "axes fraction"), textcoords="offset points", fontsize=9)
    ax.grid(axis="x", visible=False)
    ax.set(xlabel="solve time (ms)", ylabel="solves",
           title=f"PDG solve time, all {solve['n']} solves ({solve['feasible']} feasible)")
    save(fig, "solve_time_histogram.png")


def main() -> None:
    traj = np.load(os.path.join(RESULTS, "mission_trajectory.npz"))
    mission_profile(traj, read_json("mission.json"))
    landing_burn(traj)
    touchdown_scatter(read_json("dispersion.json"))
    solve_times(read_json("pdg_solve.json"))


if __name__ == "__main__":
    main()
