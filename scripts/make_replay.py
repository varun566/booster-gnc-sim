"""Build the interactive mission replay, one self-contained web page.

  python scripts/make_replay.py

Flies the nominal mission and the first 100 cases of the dispersion benchmark again, samples them,
and writes docs/replay/index.html. The page only plays back these samples. It simulates nothing.
"""
import json
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gnc import landing
from gnc.atmosphere import atmosphere, speed_of_sound
from gnc.constants import G0, MU_EARTH, OMEGA_EARTH, R_EARTH
from gnc.dynamics import air_relative_velocity, drag_force
from gnc.frames import rot_eci_to_ecef
from gnc.guidance.pdg import PDGSolver
from gnc.landing import fly_landing
from gnc.mission import BOOSTER_DRY, MissionConfig, fly_mission
from gnc.vehicle import Vehicle
from scripts.benchmark_pdg import M0, R0, V0, sample_case
from scripts.common import ROOT

CASES, SEED = 100, 7                                     # the same cases as results/dispersion.csv
OUT = os.path.join(ROOT, "docs", "replay", "index.html")
TEMPLATE = os.path.join(ROOT, "scripts", "replay_template.html")
BURNS = ("ascent", "boostback", "entry burn", "landing burn")


def fly_and_record_plans() -> tuple[dict, list[tuple[np.ndarray, dict]]]:
    """Fly the mission and keep each guidance cycle's (state, plan). The flight itself is unchanged."""
    plans, original = [], landing.replan

    def recording(solver: PDGSolver, x: np.ndarray, tgo: float, margin: float = 0.0) -> tuple:
        result = original(solver, x, tgo, margin)
        if result[0] is not None:
            plans.append((x.copy(), result[0]))
        return result

    landing.replan = recording
    try:
        return fly_mission(), plans
    finally:
        landing.replan = original


def phase_samples(phase: str, t: np.ndarray, x: np.ndarray, east: np.ndarray, r0: np.ndarray,
                  cfg: MissionConfig) -> list[list[float]]:
    """Rows of [t, downrange km, altitude km, air speed m/s, mass t, thrust MN, throttle, pitch deg,
    dynamic pressure kPa, Mach]. Pitch is the thrust direction from vertical, positive to the east.
    """
    veh = {"ascent": cfg.stack, "landing burn": cfg.booster_one_engine}.get(phase, cfg.booster_three_engines)
    rows = []
    for i in range(len(t)):
        a, b = max(i - 1, 0), min(i + 1, len(t) - 1)
        r, v, m = x[i, :3], x[i, 3:6], x[i, 6]
        up = r / np.linalg.norm(r)
        h = np.linalg.norm(r) - R_EARTH
        temp, pressure, rho = atmosphere(max(h, 0.0))
        v_air = air_relative_velocity(r, v, OMEGA_EARTH)
        speed = np.linalg.norm(v_air)
        thrust, throttle, pitch = 0.0, 0.0, 0.0
        if phase in BURNS and t[b] > t[a]:
            # The trajectory stores states only, so thrust comes from propellant flow and its
            # direction from Newton's second law: T = m (dv/dt - g) - D.
            mdot = (x[a, 6] - x[b, 6]) / (t[b] - t[a])
            throttle = mdot / veh.mdot_max
            thrust = max(mdot * veh.isp_vac * G0 - pressure * veh.exit_area, 0.0)
            force = m * ((x[b, 3:6] - x[a, 3:6]) / (t[b] - t[a]) + MU_EARTH * r / np.linalg.norm(r)**3)
            force = force - drag_force(veh, v_air, temp, rho)
            here = rot_eci_to_ecef(t[i]).T @ east                    # pad's east, in inertial axes
            east_here = here - (here @ up) * up
            pitch = math.degrees(math.atan2(force @ east_here / np.linalg.norm(east_here), force @ up))
        ecef = rot_eci_to_ecef(t[i]) @ r
        down = R_EARTH * math.atan2(ecef @ east, ecef @ r0)
        mach = speed / speed_of_sound(h) if h < 86_000.0 else 0.0     # no atmosphere model above 86 km
        rows.append([round(float(t[i]), 2), round(down / 1e3, 5), round(max(h, 0.0) / 1e3, 5),
                     round(float(speed), 1), round(m / 1e3, 2), round(thrust / 1e6, 3), round(throttle, 3),
                     round(pitch, 1), round(0.5 * rho * speed**2 / 1e3, 2), round(float(mach), 2)])
    return rows


def mission_data() -> dict:
    res, plans = fly_and_record_plans()
    traj, summary, cfg = res["trajectory"], res["summary"], MissionConfig()
    t, x, phase = traj["t"], traj["x"], traj["phase"]
    r0 = rot_eci_to_ecef(0.0) @ x[0, :3] / np.linalg.norm(x[0, :3])
    east = np.cross([0.0, 0.0, 1.0], r0)
    east /= np.linalg.norm(east)
    cuts = [0, *(i for i in range(1, len(t)) if phase[i] != phase[i - 1]), len(t)]
    phases = []
    for a, b in zip(cuts, cuts[1:], strict=False):
        name = str(phase[a])
        step = {"coast": 10, "descent": 5, "landing burn": 5}.get(name, 3)       # samples to skip
        keep = np.unique(np.append(np.arange(a, b, step), b - 1))
        phases.append({"name": name, "rows": phase_samples(name, t[keep], x[keep], east, r0, cfg)})
    hist = traj["landing"]
    t_ign = next(e["t_s"] for e in summary["events"] if e["event"] == "landing burn ignition")
    cycles = []
    for state, plan in plans:
        k = int(np.argmin(np.abs(hist[:, 1:8] - state).sum(axis=1)))
        path = plan["r"][:, [0, 2]] / 1e3
        cycles.append([round(t_ign + hist[k, 0], 2), path[::2].round(4).ravel().tolist()])
    return {"phases": phases, "events": summary["events"], "plans": cycles, "dry_t": BOOSTER_DRY / 1e3,
            "upper_t": cfg.upper_stage_mass / 1e3,
            "summary": {k: summary[k] for k in ("landing_miss_m", "touchdown_speed_mps", "propellant_left_kg",
                                                "guidance_solves", "entry_max_q_with_burn_pa",
                                                "entry_max_q_without_burn_pa")}}


def dispersed_block(cases: range) -> list[dict]:
    """Fly some dispersed landings. Each path is a flat list of [east, north, up] every 0.5 s."""
    solver = PDGSolver(Vehicle())
    tf = solver.best_time_of_flight(R0, V0, M0)
    out = []
    for i in cases:
        case = sample_case(SEED, i)
        case.pop("case")
        res = fly_landing(solver, tf=tf, record=True, **case)
        out.append({"t": round(res["t"], 2), "miss": round(res["miss"], 4),
                    "v": round(res["touchdown_speed"], 3), "end": [round(float(c), 3) for c in res["r"][:2]],
                    "path": res["history"][::25, 1:4].round(1).ravel().tolist()})
    return out


def main() -> None:
    workers = min(os.cpu_count() or 1, 10)
    with ProcessPoolExecutor(workers) as ex:
        nominal = ex.submit(mission_data)
        blocks = list(ex.map(dispersed_block, [range(i, CASES, 20) for i in range(20)]))
        data = nominal.result()
    data["landings"] = [blocks[i % 20][i // 20] for i in range(CASES)]
    with open(TEMPLATE) as fh:
        page = fh.read()
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w") as fh:
        fh.write(page.replace("/*REPLAY_DATA*/null", json.dumps(data, separators=(",", ":"))))
    print(f"wrote {os.path.relpath(OUT, ROOT)}, {os.path.getsize(OUT) / 1024:.0f} kB")


if __name__ == "__main__":
    main()
