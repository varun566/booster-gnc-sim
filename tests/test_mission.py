import json
import math
from pathlib import Path

import numpy as np
import pytest

from gnc import frames
from gnc.constants import OMEGA_EARTH
from gnc.dynamics import air_relative_velocity
from gnc.events import predict_impact, surface_distance
from gnc.guidance.ascent import AscentProgram, ascent_control
from gnc.guidance.boostback import BoostbackConfig, fly_boostback
from gnc.guidance.entry import entry_control
from gnc.guidance.pdg import PDGSolver, find_ignition
from gnc.mission import MissionConfig, fly_mission

CFG = MissionConfig()
LAT, LON = math.radians(CFG.lat_deg), math.radians(CFG.lon_deg)


def eci_state(r_enu, v_enu, m):
    r, v = frames.enu_to_eci(np.array(r_enu, float), np.array(v_enu, float), 0.0, LAT, LON)
    return np.concatenate([r, v, [m]])


def to_enu(vec):
    return frames.rot_ecef_to_enu(LAT, LON) @ vec


def test_ascent_program_vertical_then_kick_then_gravity_turn():
    ctrl = ascent_control(CFG.stack, AscentProgram(kick_time=10, kick_duration=5, kick_angle_deg=3.0))
    x = eci_state([0, 0, 1000.0], [20.0, 0.0, 100.0], 450e3)
    unit = lambda T: to_enu(T / np.linalg.norm(T))                     # noqa: E731
    assert unit(ctrl(5.0, x)) == pytest.approx([0, 0, 1], abs=1e-9)
    kick = math.radians(3.0)
    assert unit(ctrl(12.0, x)) == pytest.approx([math.sin(kick), 0, math.cos(kick)], abs=1e-9)
    along_v = np.array([20.0, 0.0, 100.0]) / np.hypot(20.0, 100.0)
    assert unit(ctrl(20.0, x)) == pytest.approx(along_v, abs=1e-9)


def test_entry_thrust_is_retrograde():
    x = eci_state([0, 0, 30e3], [-100.0, 5.0, -900.0], 45e3)
    T = entry_control(CFG.booster_three_engines)(0.0, x)
    v_rel = air_relative_velocity(x[:3], x[3:6], OMEGA_EARTH)
    assert T @ v_rel == pytest.approx(-np.linalg.norm(T) * np.linalg.norm(v_rel))


def test_boostback_brings_an_unpowered_impact_point_to_the_target():
    veh = CFG.booster_three_engines
    x = eci_state([0, 0, 70e3], [1400.0, 20.0, 700.0], 90e3)
    lz = frames.geodetic_to_ecef(LAT, LON)
    predict = lambda t, s: predict_impact(veh, t, s, dt=2.0).r_ecef    # noqa: E731
    start_error = surface_distance(predict(0.0, x), lz)
    bb = fly_boostback(veh, predict, lz, 0.0, x, veh.m_dry, BoostbackConfig(tolerance=50.0))
    assert start_error > 100e3
    assert bb["errors"][-1] < 100.0
    assert np.all(np.diff(bb["errors"]) < 0)                            # the error only ever shrinks


def test_boostback_stops_at_the_propellant_floor():
    veh = CFG.booster_three_engines
    x = eci_state([0, 0, 70e3], [1400.0, 0.0, 700.0], 50e3)
    bb = fly_boostback(veh, lambda t, s: predict_impact(veh, t, s, dt=5.0).r_ecef,
                       frames.geodetic_to_ecef(LAT, LON), 0.0, x, 45e3)
    assert bb["reason"] == "propellant floor"


def test_ignition_search_takes_the_first_feasible_sample():
    solver = PDGSolver(CFG.booster_one_engine)
    # Falling at 350 m/s: the 8 t budget is too small from 9 km and enough lower down.
    h = np.array([9000.0, 7000.0, 5000.0, 4000.0, 300.0])
    r = np.column_stack([np.zeros(5), np.zeros(5), h])
    v = np.tile([0.0, 0.0, -350.0], (5, 1))
    m = np.full(5, 38_000.0)                  # 8 t above dry mass
    found = find_ignition(solver, r, v, m, reserve=500.0)
    assert found is not None
    k, tf = found
    assert 0 < k < 4
    assert m[k] - solver.solve(r[k], v[k], m[k], tf)["fuel"] >= solver.veh.m_dry + 500.0
    assert find_ignition(solver, r[:k], v[:k], m[:k], reserve=500.0) is None
    assert find_ignition(solver, r[4:], v[4:], m[4:], reserve=500.0) is None      # too low to stop


@pytest.fixture(scope="module")
def mission():
    return fly_mission()


@pytest.mark.slow
def test_nominal_mission_lands_on_the_pad(mission):
    s = mission["summary"]
    assert s["landing_miss_m"] < 1.0
    assert s["touchdown_speed_mps"] < 2.0
    assert not s["out_of_propellant"] and s["propellant_left_kg"] > 0


@pytest.mark.slow
def test_entry_burn_brings_max_q_below_the_limit(mission):
    s = mission["summary"]
    assert s["entry_max_q_with_burn_pa"] < s["entry_q_limit_pa"] < s["entry_max_q_without_burn_pa"]


@pytest.mark.slow
def test_mission_events_are_in_order(mission):
    names = [e["event"] for e in mission["summary"]["events"]]
    assert names == ["liftoff", "ascent max-Q", "MECO", "stage separation", "boostback start",
                     "boostback cutoff", "apogee", "entry burn start", "entry burn cutoff",
                     "landing burn ignition", "touchdown"]
    times = [e["t_s"] for e in mission["summary"]["events"]]
    assert times == sorted(times)


@pytest.mark.slow
def test_mission_mass_bookkeeping(mission):
    """Liftoff mass = dry mass + upper stage + every burn + what is left."""
    s = mission["summary"]
    total = CFG.booster_one_engine.m_dry + CFG.upper_stage_mass + s["propellant_left_kg"]
    assert total + sum(s["propellant_kg"].values()) == pytest.approx(CFG.liftoff_mass, abs=0.1)


@pytest.mark.slow
def test_state_is_continuous_between_phases(mission):
    """No jumps in position or velocity at any handoff, including ECI to ENU."""
    t, x = mission["trajectory"]["t"], mission["trajectory"]["x"]
    dt = np.diff(t)
    assert np.all(dt >= 0)
    jump = np.linalg.norm(np.diff(x[:, :3], axis=0) - 0.5 * (x[1:, 3:6] + x[:-1, 3:6]) * dt[:, None], axis=1)
    assert jump.max() < 1.0
    assert np.linalg.norm(np.diff(x[:, 3:6], axis=0), axis=1).max() < 60.0 * max(dt.max(), 0.1)


@pytest.mark.slow
def test_nominal_mission_matches_golden_file(mission):
    """Tolerances allow for solver differences between platforms after landing-burn ignition."""
    golden = json.loads((Path(__file__).parent / "golden_mission.json").read_text())
    s = mission["summary"]
    for got, ref in zip(s["events"], golden["events"], strict=True):
        assert got["event"] == ref["event"]
        loose = ref["event"] == "touchdown"
        assert got["t_s"] == pytest.approx(ref["t_s"], abs=3.0 if loose else 0.6)
        assert got["altitude_m"] == pytest.approx(ref["altitude_m"], rel=0.05, abs=1.0)
        assert got["air_speed_mps"] == pytest.approx(ref["air_speed_mps"], rel=0.01, abs=0.1)
        assert got["mass_kg"] == pytest.approx(ref["mass_kg"], rel=0.02 if loose else 1e-3)
    assert s["ascent_max_q_pa"] == pytest.approx(golden["ascent_max_q_pa"], rel=1e-3)
    assert s["entry_max_q_with_burn_pa"] == pytest.approx(golden["entry_max_q_with_burn_pa"], rel=0.02)
