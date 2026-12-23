import math
import time

import numpy as np
import pytest

from gnc.constants import G0
from gnc.guidance.pdg import PDGSolver
from gnc.landing import fly_landing, replan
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


@pytest.mark.slow
def test_closed_loop_nominal_landing(setup):
    _, solver, tf = setup
    res = fly_landing(solver, R0, V0, M0, tf)
    assert res["miss"] < 1.0
    assert res["touchdown_speed"] < 2.0


@pytest.mark.slow
def test_closed_loop_with_dispersions(setup):
    _, solver, tf = setup
    res = fly_landing(solver, R0, V0, M0, tf, wind=np.array([8.0, -5.0, 0.0]),
                      thrust_scale=0.97, isp_scale=0.99, cd_scale=1.2)
    assert res["miss"] < 1.0
    assert res["touchdown_speed"] < 2.0


@pytest.mark.slow
def test_nominal_landing_matches_reference(setup):
    """Regression check. The starter gave 3308.19 kg, but a third of its solves stopped early.

    The reference was recorded again after the solver variables were scaled and after guidance
    gained its flight-time margin. test_dynamics.py still
    checks that the flight dynamics match the starter exactly.
    """
    _, solver, tf = setup
    res = fly_landing(solver, R0, V0, M0, tf)
    assert res["fuel"] == pytest.approx(3476.653, rel=1e-2)
    assert res["touchdown_speed"] == pytest.approx(0.99968, abs=0.02)


@pytest.mark.slow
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


def _random_starts(n=50, seed=11):
    rng = np.random.default_rng(seed)
    return [(np.array([*rng.uniform(-400, 400, 2), rng.uniform(1200, 2000)]),
             np.array([*rng.uniform(-20, 20, 2), rng.uniform(-100, -60)]),
             rng.uniform(24_500.0, 27_000.0)) for _ in range(n)]


@pytest.mark.parametrize("case", range(50))
def test_constraints_hold_from_random_starts(setup, case):
    veh, solver, _ = setup
    r0, v0, m0 = _random_starts()[case]
    sol = solver.solve(r0, v0, m0, 24.0)
    assert sol["ok"]
    u = np.linalg.norm(sol["u"], axis=1)
    T = np.linalg.norm(sol["thrust"], axis=1)
    assert T.min() >= 0.99 * veh.thrust_min and T.max() <= 1.01 * veh.thrust_max
    assert np.all(sol["u"][:, 2] >= math.cos(math.radians(veh.max_tilt_deg)) * u - 1e-3)
    horiz = np.linalg.norm(sol["r"][:, :2], axis=1)
    assert np.all(horiz * math.tan(math.radians(10.0)) <= sol["r"][:, 2] - solver.target[2] + 1e-2)
    assert np.allclose(sol["r"][-1], solver.target, atol=1e-2)
    assert np.allclose(sol["v"][-1], solver.v_final, atol=1e-2)
    assert sol["m"][-1] >= veh.m_dry - 0.1
    # Lossless: mass actually burned equals the flow for the thrust used, so the slack is tight.
    burned = np.log(m0 / sol["m"][-1])
    assert burned == pytest.approx(u.sum() * sol["dt"] / (veh.isp * G0), rel=1e-3)


# One standard deviation of each dispersion in scripts/benchmark_pdg.py, applied at +3 sigma.
THREE_SIGMA = {
    "thrust": {"thrust_scale": 1.06}, "isp": {"isp_scale": 1.03}, "cd": {"cd_scale": 1.30},
    "wind": {"wind": np.array([15.0, 15.0, 0.0])}, "mass": {"m0": 1.06 * M0},
    "position": {"r0": R0 + np.array([150.0, 150.0, 300.0])},
}


@pytest.mark.slow
@pytest.mark.parametrize("name", THREE_SIGMA)
def test_closed_loop_lands_at_three_sigma(setup, name):
    _, solver, tf = setup
    kw = {"r0": R0, "v0": V0, "m0": M0, "tf": tf} | THREE_SIGMA[name]
    res = fly_landing(solver, **kw)
    assert res["miss"] < 1.0
    assert res["touchdown_speed"] < 2.0
    assert not res["out_of_prop"]


@pytest.mark.slow
def test_time_margin_stops_thrust_direction_swings(setup):
    """Drag puts the vehicle behind its plan. Without a margin, guidance tilts hard to catch up."""
    _, solver, tf = setup
    old = fly_landing(solver, R0, V0, M0, tf, time_margin=0.0)
    new = fly_landing(solver, R0, V0, M0, tf)
    assert old["max_turn_deg"] > 20.0
    assert new["max_turn_deg"] < 5.0
    assert new["miss"] < 1.0 and new["touchdown_speed"] < 2.0


def test_replan_keeps_the_margin_above_the_shortest_flight_time(setup):
    _, solver, tf = setup
    x = np.concatenate([R0, V0, [M0]])
    plan, tgo, _ = replan(solver, x, tf, margin=0.03)          # tf is close to the shortest feasible time
    assert plan is not None and tf < tgo < 1.1 * tf
    assert solver.solve(R0, V0, M0, 0.97 * tgo)["ok"]          # arriving 3% earlier is still possible
    assert not solver.solve(R0, V0, M0, 0.95 * tgo)["ok"]      # but the stretch was not excessive
    again, same, solves = replan(solver, x, 1.2 * tf, margin=0.03)
    assert again is not None and same == 1.2 * tf and solves == 2   # already has margin: unchanged
