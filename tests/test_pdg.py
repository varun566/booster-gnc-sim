import math
import time

import numpy as np
import pytest

from gnc.guidance.pdg import PDGSolver
from gnc.landing import fly_landing
from gnc.vehicle import ILLUSTRATIVE_CD_TABLE, Vehicle

R0 = np.array([400.0, -300.0, 1500.0])
V0 = np.array([-20.0, 15.0, -90.0])
M0 = 25_000.0


@pytest.fixture(scope="module")
def setup():
    veh = Vehicle()
    solver = PDGSolver(veh, n_nodes=40)
    tf = solver.best_time_of_flight(R0, V0, M0)
    return veh, solver, tf


def test_problem_is_dpp(setup):
    _, solver, _ = setup
    assert solver.prob.is_dcp(dpp=True)


def test_open_loop_plan_meets_constraints(setup):
    veh, solver, tf = setup
    sol = solver.solve(R0, V0, M0, tf)
    assert sol["ok"]
    T = np.linalg.norm(sol["thrust"], axis=1)
    assert T.min() >= veh.thrust_min * 0.99 and T.max() <= veh.thrust_max * 1.01
    tilt = np.degrees(np.arccos(sol["thrust"][:, 2] / T))
    assert tilt.max() <= veh.max_tilt_deg + 0.5
    assert np.allclose(sol["r"][-1], solver.target, atol=1e-3)
    assert np.allclose(sol["v"][-1], solver.v_final, atol=1e-3)
    horiz = np.linalg.norm(sol["r"][:, :2] - solver.target[:2], axis=1)
    assert np.all(horiz * math.tan(math.radians(10.0)) <= sol["r"][:, 2] - solver.target[2] + 1e-3)


def test_resolve_is_fast(setup):
    _, solver, tf = setup
    times = []
    for _ in range(10):
        t = time.perf_counter()
        solver.solve(R0, V0, M0, tf)
        times.append(time.perf_counter() - t)
    assert np.median(times) < 0.25          # loose bound for CI runners


def test_closed_loop_nominal_landing(setup):
    _, solver, tf = setup
    res = fly_landing(solver, R0, V0, M0, tf)
    assert res["miss"] < 1.0
    assert res["touchdown_speed"] < 2.0


def test_closed_loop_with_dispersions(setup):
    _, solver, tf = setup
    res = fly_landing(solver, R0, V0, M0, tf, wind=np.array([8.0, -5.0, 0.0]),
                      thrust_scale=0.97, isp_scale=0.99, cd_scale=1.2)
    assert res["miss"] < 1.0
    assert res["touchdown_speed"] < 2.0


def test_starter_landing_is_unchanged(setup):
    """Nominal closed-loop landing recorded from the starter: fuel 3308.19 kg, touchdown 0.99968 m/s."""
    _, solver, tf = setup
    res = fly_landing(solver, R0, V0, M0, tf)
    assert res["fuel"] == pytest.approx(3308.186, rel=1e-2)
    assert res["touchdown_speed"] == pytest.approx(0.99968, abs=0.02)


def test_landing_works_with_pressure_dependent_engine_and_mach_drag():
    veh = Vehicle(isp_vac=310.0, exit_area=0.6, cd_table=ILLUSTRATIVE_CD_TABLE)
    solver = PDGSolver(veh)
    tf = solver.best_time_of_flight(R0, V0, M0)
    plan = solver.solve(R0, V0, M0, tf)
    # The planned burn must use more propellant than the same thrust would in vacuum.
    thrust = np.linalg.norm(plan["thrust"], axis=1)
    assert plan["fuel"] > sum(veh.mass_flow(T, 0.0) * plan["dt"] for T in thrust)
    res = fly_landing(solver, R0, V0, M0, tf)
    assert res["miss"] < 1.0
    assert res["touchdown_speed"] < 2.0
