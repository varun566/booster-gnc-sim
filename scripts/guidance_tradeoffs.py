"""Guidance trade-off studies. Writes results/guidance_tradeoffs.json.

  python scripts/guidance_tradeoffs.py [--cases 40]

1. drag_study: plan with drag-free PDG and with SCvx, then fly each plan open loop and closed loop
   at several drag levels. SCvx plans with the same drag level that is flown.
2. sweep: guidance rate and terminal gate height, flown over the benchmark's dispersed cases.
"""
import argparse
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gnc.guidance.pdg import PDGSolver
from gnc.guidance.scvx import SCvxSolver
from gnc.landing import fly_landing, fly_open_loop
from gnc.mission import MissionConfig
from gnc.vehicle import Vehicle
from scripts.benchmark_pdg import M0, R0, V0, sample_case
from scripts.common import write_json

# (vehicle, r0, v0, m0, time-of-flight search range). The second start is close to the nominal
# mission's ignition state, where drag is about as strong as engine thrust.
STARTS = {
    "benchmark start, 1.5 km at 93 m/s": (Vehicle(), R0, V0, M0, (12.0, 40.0)),
    "mission-like start, 9.5 km at 534 m/s": (
        MissionConfig().booster_one_engine, np.array([390.0, -20.0, 9460.0]),
        np.array([-60.0, 3.0, -530.0]), 44_000.0, (26.0, 50.0)),
}
DRAG_LEVELS = [0.0, 0.5, 1.0, 1.5]
RATES_HZ = [1.0, 2.0, 4.0, 10.0]
GATES_M = [2.5, 5.0, 10.0, 20.0]


def drag_case(args: tuple[str, str, float]) -> dict:
    start, planner, level = args
    veh, r0, v0, m0, (t_lo, t_hi) = STARTS[start]
    solver = PDGSolver(veh) if planner == "PDG" else SCvxSolver(veh, cd_scale=level)
    row = {"start": start, "planner": planner, "drag_level": level}
    try:
        tf = solver.best_time_of_flight(r0, v0, m0, t_lo, t_hi)
    except ValueError:
        return row | {"feasible": False}
    plan = solver.solve(r0, v0, m0, tf)
    if not plan["ok"]:
        return row | {"feasible": False}
    x = fly_open_loop(solver, plan, r0, v0, m0, cd_scale=level)
    land = fly_landing(solver, r0, v0, m0, tf, cd_scale=level)
    return row | {
        "feasible": True, "time_of_flight_s": float(tf), "planned_fuel_kg": float(plan["fuel"]),
        "open_loop_fuel_kg": float(m0 - x[6]),
        "open_loop_position_error_m": float(np.linalg.norm(x[:3] - solver.target)),
        "open_loop_velocity_error_mps": float(np.linalg.norm(x[3:6] - solver.v_final)),
        "closed_loop_fuel_kg": float(land["fuel"]), "closed_loop_miss_m": land["miss"],
        "closed_loop_touchdown_mps": land["touchdown_speed"],
        "closed_loop_time_s": land["t"], "out_of_propellant": land["out_of_prop"],
        "iterations": plan.get("iterations", 1)}


def time_planners(n: int = 30) -> dict:
    """Median time for one plan in ms, run alone in this process so workers do not disturb it."""
    out = {}
    for start, (veh, r0, v0, m0, (t_lo, t_hi)) in STARTS.items():
        for name, solver in (("PDG", PDGSolver(veh)), ("SCvx", SCvxSolver(veh))):
            tf = solver.best_time_of_flight(r0, v0, m0, t_lo, t_hi)
            times = []
            for _ in range(n):
                t = time.perf_counter()
                solver.solve(r0, v0, m0, tf)
                times.append(1000.0 * (time.perf_counter() - t))
            out[f"{name}, {start}"] = float(np.median(times))
    return out


def sweep_flights(args: tuple[float, float, int, int]) -> list[dict]:
    """Fly a slice of the dispersed cases. Seeds are per case, so slicing does not change results."""
    rate, gate, first, last = args
    solver = PDGSolver(Vehicle(), target=(0.0, 0.0, gate))
    tf = solver.best_time_of_flight(R0, V0, M0)
    runs = []
    for i in range(first, last):
        c = sample_case(7, i)
        runs.append(fly_landing(solver, c["r0"], c["v0"], c["m0"], tf, wind=c["wind"], guidance_dt=1.0 / rate,
                                thrust_scale=c["thrust_scale"], isp_scale=c["isp_scale"],
                                cd_scale=c["cd_scale"]))
    return runs


def summarize(rate: float, gate: float, runs: list[dict]) -> dict:
    miss = np.array([r["miss"] for r in runs])
    speed = np.array([r["touchdown_speed"] for r in runs])
    return {"rate_hz": rate, "gate_m": gate, "cases": len(runs),
            "within_1m_pct": float(100 * np.mean(miss < 1.0)),
            "miss_p95_m": float(np.percentile(miss, 95)),
            "touchdown_p95_mps": float(np.percentile(speed, 95)),
            "fuel_mean_kg": float(np.mean([r["fuel"] for r in runs])),
            "out_of_propellant": sum(bool(r["out_of_prop"]) for r in runs),
            "solves_per_flight_second": float(np.mean([r["solves"] / r["t"] for r in runs]))}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--cases", type=int, default=40)
    ap.add_argument("--workers", type=int, default=os.cpu_count())
    a = ap.parse_args()
    with ProcessPoolExecutor(a.workers) as ex:
        jobs = [(s, p, d) for s in STARTS for d in DRAG_LEVELS for p in ("PDG", "SCvx")]
        # Everything is queued at once, in small slices, so no worker sits idle behind a long job.
        drag_jobs = [ex.submit(drag_case, j) for j in jobs]
        sweep_jobs = {(r, g): [ex.submit(sweep_flights, (r, g, i, min(i + 10, a.cases)))
                               for i in range(0, a.cases, 10)] for r in reversed(RATES_HZ) for g in GATES_M}
        drag = [j.result() for j in drag_jobs]
        sweep = [summarize(r, g, [run for j in sweep_jobs[r, g] for run in j.result()])
                 for r in RATES_HZ for g in GATES_M]
    plan_ms = time_planners()
    write_json("guidance_tradeoffs.json",
               {"drag_study": drag, "plan_time_median_ms": plan_ms, "sweep": sweep})
    print(plan_ms)
    for row in drag + sweep:
        print("  ".join(f"{k}={v:.2f}" if isinstance(v, float) else f"{k}={v}" for k, v in row.items()))


if __name__ == "__main__":
    main()
