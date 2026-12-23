"""Benchmarks for the landing guidance.

  python scripts/benchmark_pdg.py solve --n 200
  python scripts/benchmark_pdg.py dispersion --cases 500 --workers 4 --seed 7

Writes results/pdg_solve.json, results/dispersion.json and one row per case to results/dispersion.csv.
"""
import argparse
import csv
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from gnc.guidance.pdg import PDGSolver
from gnc.landing import fly_landing
from gnc.vehicle import Vehicle
from scripts.common import write_json

R0 = np.array([400.0, -300.0, 1500.0])
V0 = np.array([-20.0, 15.0, -90.0])
M0 = 25_000.0


def sample_case(seed, i):
    rng = np.random.default_rng([seed, i])     # per-case stream: results do not depend on worker count
    return {
        "case": i,
        "r0": R0 + rng.normal(0, [50.0, 50.0, 100.0]),
        "v0": V0 + rng.normal(0, [5.0, 5.0, 5.0]),
        "m0": M0 * (1 + rng.normal(0, 0.02)),
        "thrust_scale": 1 + rng.normal(0, 0.02),
        "isp_scale": 1 + rng.normal(0, 0.01),
        "cd_scale": 1 + rng.normal(0, 0.10),
        "wind": np.array([rng.normal(0, 5.0), rng.normal(0, 5.0), 0.0]),
    }


_solver = None
_tf = None


def _init():
    global _solver, _tf
    _solver = PDGSolver(Vehicle(), n_nodes=40)
    _tf = _solver.best_time_of_flight(R0, V0, M0)


def run_case(args):
    seed, i = args
    c = sample_case(seed, i)
    t = time.perf_counter()
    res = fly_landing(_solver, c["r0"], c["v0"], c["m0"], _tf, wind=c["wind"],
                      thrust_scale=c["thrust_scale"], isp_scale=c["isp_scale"],
                      cd_scale=c["cd_scale"])
    return {"case": i, "x_m": float(res["r"][0]), "y_m": float(res["r"][1]),
            "miss_m": res["miss"], "touchdown_mps": res["touchdown_speed"],
            "fuel_kg": float(res["fuel"]), "solves": res["solves"], "fails": res["fails"],
            "out_of_prop": res["out_of_prop"],
            "max_turn_deg": res["max_turn_deg"],
            "wall_s": time.perf_counter() - t}


def bench_solve(n):
    _init()
    rng = np.random.default_rng(0)
    times, ok = [], []
    for _ in range(n):
        r0 = R0 + rng.normal(0, [50, 50, 100])
        v0 = V0 + rng.normal(0, 5, 3)
        t = time.perf_counter()
        sol = _solver.solve(r0, v0, M0, _tf)
        times.append(time.perf_counter() - t)
        ok.append(sol["ok"])
    ms = 1000 * np.array(times)
    # The flight time is fixed at the nominal optimum, so some dispersed starts have no solution.
    # Those solves are timed too, but the feasible ones are also reported alone.
    good = ms[np.array(ok)]
    print(f"solves={n} median={np.median(ms):.1f} ms p95={np.percentile(ms, 95):.1f} ms "
          f"max={ms.max():.1f} ms feasible={len(good)} feasible-only median={np.median(good):.1f} ms")
    write_json("pdg_solve.json", {
        "n": n, "nodes": 40, "solver": "Clarabel", "feasible": len(good),
        "feasible_median_ms": float(np.median(good)), "feasible_p95_ms": float(np.percentile(good, 95)),
        "median_ms": float(np.median(ms)),
        "p95_ms": float(np.percentile(ms, 95)), "max_ms": float(ms.max()), "times_ms": ms.round(3).tolist()})


def bench_dispersion(cases, workers, seed, out):
    t = time.perf_counter()
    with ProcessPoolExecutor(max_workers=workers, initializer=_init) as ex:
        rows = list(ex.map(run_case, [(seed, i) for i in range(cases)], chunksize=4))
    wall = time.perf_counter() - t
    miss = np.array([r["miss_m"] for r in rows])
    vtd = np.array([r["touchdown_mps"] for r in rows])
    print(f"cases={cases} workers={workers} wall={wall:.0f} s")
    print(f"within 1 m: {100 * np.mean(miss < 1.0):.1f}%   miss p95={np.percentile(miss, 95):.3f} m")
    print(f"touchdown speed p95={np.percentile(vtd, 95):.2f} m/s  max={vtd.max():.2f} m/s")
    print(f"guidance cycles with no feasible plan: {sum(r['fails'] for r in rows)}")
    print(f"cases that ran out of propellant: {sum(bool(r['out_of_prop']) for r in rows)}")
    fuel = np.array([r["fuel_kg"] for r in rows])
    write_json("dispersion.json", {
        "cases": cases, "seed": seed, "within_1m_pct": float(100 * np.mean(miss < 1.0)),
        "miss_p95_m": float(np.percentile(miss, 95)), "miss_max_m": float(miss.max()),
        "touchdown_p95_mps": float(np.percentile(vtd, 95)), "touchdown_max_mps": float(vtd.max()),
        "touchdown_under_2mps_pct": float(100 * np.mean(vtd < 2.0)),
        "fuel_p99_kg": float(np.percentile(fuel, 99)),
        "max_turn_p95_deg": float(np.percentile([r["max_turn_deg"] for r in rows], 95)),
        "max_turn_max_deg": max(r["max_turn_deg"] for r in rows),
        "out_of_propellant_cases": sum(bool(r["out_of_prop"]) for r in rows),
        "guidance_cycles_without_plan": sum(r["fails"] for r in rows),
        "cases_with_a_failed_cycle": sum(r["fails"] > 0 for r in rows)})
    if out:
        os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
        with open(out, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("solve")
    s.add_argument("--n", type=int, default=200)
    d = sub.add_parser("dispersion")
    d.add_argument("--cases", type=int, default=500)
    d.add_argument("--workers", type=int, default=os.cpu_count())
    d.add_argument("--seed", type=int, default=7)
    d.add_argument("--out", default="results/dispersion.csv")
    a = ap.parse_args()
    if a.cmd == "solve":
        bench_solve(a.n)
    else:
        bench_dispersion(a.cases, a.workers, a.seed, a.out)
