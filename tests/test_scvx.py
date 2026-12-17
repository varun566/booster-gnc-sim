import math

import numpy as np
import pytest

from gnc.guidance.pdg import PDGSolver
from gnc.guidance.scvx import SCvxSolver
from gnc.landing import fly_landing, fly_open_loop
from gnc.vehicle import Vehicle

R0 = np.array([400.0, -300.0, 1500.0])
V0 = np.array([-20.0, 15.0, -90.0])
M0 = 25_000.0
TF = 19.5


@pytest.fixture(scope="module")
def scvx():
    solver = SCvxSolver(Vehicle())
    return solver, solver.solve(R0, V0, M0, TF)


def test_scvx_problem_is_dpp(scvx):
    assert scvx[0].prob_drag.is_dcp(dpp=True)


def test_scvx_converges_in_under_15_iterations(scvx):
    sol = scvx[1]
    assert sol["ok"]
    assert sol["iterations"] < 15
    assert sol["defect"] < 0.05                         # m/s per step: no virtual control left


def test_scvx_plan_meets_constraints(scvx):
    solver, sol = scvx
    veh = solver.veh
    T = np.linalg.norm(sol["thrust"], axis=1)
    assert T.min() >= 0.99 * veh.thrust_min and T.max() <= 1.01 * veh.thrust_max
    tilt = np.degrees(np.arccos(sol["thrust"][:, 2] / T))
    assert tilt.max() <= veh.max_tilt_deg + 0.5
    assert np.allclose(sol["r"][-1], solver.target, atol=1e-3)
    assert np.allclose(sol["v"][-1], solver.v_final, atol=1e-3)
    horiz = np.linalg.norm(sol["r"][:, :2], axis=1)
    assert np.all(horiz * math.tan(math.radians(10.0)) <= sol["r"][:, 2] - solver.target[2] + 1e-3)
    assert sol["m"][-1] >= veh.m_dry


def test_scvx_open_loop_beats_drag_free_pdg(scvx):
    solver, sol = scvx
    pdg = PDGSolver(Vehicle())
    plain = pdg.solve(R0, V0, M0, TF)
    err = lambda s: np.linalg.norm(fly_open_loop(solver, s, R0, V0, M0)[:3] - solver.target)     # noqa: E731
    assert err(sol) < 1.0
    assert err(plain) > 100.0
    assert sol["fuel"] < plain["fuel"]                  # drag does part of the braking


def test_scvx_without_drag_equals_lossless_pdg():
    a = SCvxSolver(Vehicle(), cd_scale=0.0).solve(R0, V0, M0, TF)
    b = PDGSolver(Vehicle()).solve(R0, V0, M0, TF)
    assert a["fuel"] == pytest.approx(b["fuel"], rel=1e-3)


def test_scvx_reports_an_impossible_flight_time():
    assert not SCvxSolver(Vehicle()).solve(R0, V0, M0, 8.0)["ok"]


def test_open_loop_flight_without_drag_matches_the_plan():
    solver = PDGSolver(Vehicle())
    plan = solver.solve(R0, V0, M0, TF)
    x = fly_open_loop(solver, plan, R0, V0, M0, cd_scale=0.0)
    assert np.allclose(x[:3], solver.target, atol=0.05)
    assert np.allclose(x[3:6], solver.v_final, atol=0.01)
    assert M0 - x[6] == pytest.approx(plan["fuel"], rel=1e-3)


@pytest.mark.slow
def test_scvx_closed_loop_landing(scvx):
    res = fly_landing(scvx[0], R0, V0, M0, TF)
    assert res["miss"] < 1.0
    assert res["touchdown_speed"] < 2.0
