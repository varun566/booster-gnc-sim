import math

import numpy as np
import pytest

from gnc.atmosphere import atmosphere, speed_of_sound
from gnc.constants import G0, P0_SEA_LEVEL
from gnc.dynamics import drag_force
from gnc.vehicle import ILLUSTRATIVE_CD_TABLE, Vehicle

ENGINE = Vehicle(thrust_max=900e3, isp=280.0, isp_vac=310.0, exit_area=0.95, cd_table=ILLUSTRATIVE_CD_TABLE)


def test_sea_level_thrust_deficit_is_pressure_times_exit_area():
    deficit = ENGINE.full_thrust(0.0) - ENGINE.full_thrust(P0_SEA_LEVEL)
    assert deficit == pytest.approx(P0_SEA_LEVEL * ENGINE.exit_area, rel=1e-12)
    assert ENGINE.full_thrust(P0_SEA_LEVEL) == pytest.approx(ENGINE.thrust_max, rel=1e-12)


def test_explicit_mdot_max_sets_thrust():
    veh = Vehicle(isp_vac=310.0, exit_area=0.95, mdot_max=300.0)
    assert veh.full_thrust(0.0) == pytest.approx(300.0 * 310.0 * G0)


def test_mass_flow_inverts_the_thrust_equation():
    for p in (0.0, 30e3, P0_SEA_LEVEL):
        mdot = ENGINE.mass_flow(500e3, p)
        assert mdot * 310.0 * G0 - p * ENGINE.exit_area == pytest.approx(500e3)
    assert ENGINE.mass_flow(0.0, P0_SEA_LEVEL) == 0.0      # engine off burns nothing


def test_constant_isp_vehicle_ignores_pressure():
    veh = Vehicle()
    assert veh.mass_flow(400e3, P0_SEA_LEVEL) == pytest.approx(400e3 / (282.0 * G0))
    assert veh.full_thrust(0.0) == veh.full_thrust(P0_SEA_LEVEL) == pytest.approx(veh.thrust_max)


def test_cd_table_holds_endpoints_and_peaks_near_mach_1_1():
    machs, cds = ILLUSTRATIVE_CD_TABLE
    assert ENGINE.drag_coefficient(-1.0) == cds[0]
    assert ENGINE.drag_coefficient(50.0) == cds[-1]
    grid = np.linspace(0, 10, 1001)
    assert grid[np.argmax([ENGINE.drag_coefficient(m) for m in grid])] == pytest.approx(1.1, abs=0.011)
    assert Vehicle().drag_coefficient(1.1) == Vehicle().cd


def test_speed_of_sound_reference_values():
    # USSA76: 340.294 m/s at sea level and 295.069 m/s in the isothermal layer.
    assert speed_of_sound(0.0) == pytest.approx(340.294, abs=1e-2)
    assert speed_of_sound(15_000.0) == pytest.approx(295.069, abs=1e-2)


def test_drag_force_uses_mach_dependent_cd():
    temp, _, rho = atmosphere(5000.0)
    v = np.array([0.0, 0.0, -1.1 * speed_of_sound(5000.0)])
    expected = 0.5 * rho * (v @ v) * 0.82 * ENGINE.area
    D = drag_force(ENGINE, v, temp, rho)
    assert D[2] == pytest.approx(expected, rel=1e-9)       # opposes the fall
    assert math.hypot(D[0], D[1]) == 0.0
