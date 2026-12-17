import math

import numpy as np
import pytest

from gnc.constants import G0, J2_EARTH, MU_EARTH, OMEGA_EARTH, R_EARTH
from gnc.dynamics import flat, specific_energy, spherical
from gnc.integrate import propagate
from gnc.vehicle import Vehicle


def test_two_body_energy_drift_over_10_orbits():
    """Unpowered circular orbit at 400 km: RK4 energy drift must stay below 1e-6."""
    veh = Vehicle()
    r = R_EARTH + 400e3
    v = math.sqrt(MU_EARTH / r)
    x0 = np.array([r, 0, 0, 0, v, 0, 1000.0])
    period = 2 * math.pi * math.sqrt(r**3 / MU_EARTH)
    f = spherical(veh, lambda t, x: np.zeros(3))
    _, xs = propagate(f, x0, 0.0, 10 * period, dt=1.0)
    e0 = specific_energy(xs[0])
    drift = max(abs(specific_energy(x) - e0) / abs(e0) for x in xs)
    assert drift < 1e-6
    # Orbit should also close: back near the start after 10 periods.
    assert np.linalg.norm(xs[-1, :3] - x0[:3]) < 50.0


def test_rocket_equation_with_constant_gravity():
    """Vertical burn above the atmosphere: dv = Isp*g0*ln(m0/mf) - g0*t."""
    veh = Vehicle()
    thrust = 500e3
    x0 = np.array([0, 0, 100e3, 0, 0, 0, 25_000.0])     # 100 km: no drag
    f = flat(veh, lambda t, x: np.array([0.0, 0.0, thrust]))
    t_burn = 10.0
    ts, xs = propagate(f, x0, 0.0, t_burn, dt=0.01)
    m0, mf = x0[6], xs[-1, 6]
    assert mf == pytest.approx(m0 - thrust / (veh.isp * G0) * t_burn, rel=1e-9)
    dv_expected = veh.isp * G0 * math.log(m0 / mf) - G0 * t_burn
    assert xs[-1, 5] == pytest.approx(dv_expected, rel=1e-8)


# State after 50 s of powered flight through air, recorded from the starter prototype
# before rotation, J2, variable Isp and Cd(Mach) were added.
STARTER_X0 = np.array([R_EARTH + 20e3, 0, 0, 500.0, 1500.0, 100.0, 30_000.0])
STARTER_XF = [6410607.511015955, 66192.2729890396, 3888.5079896766515,
              70.35688139118176, 1339.9566298549203, 68.11669249085169, 25957.172393656983]


def test_defaults_reproduce_the_starter_trajectory():
    f = spherical(Vehicle(), lambda t, x: np.array([1e5, 2e5, 0.0]))
    _, xs = propagate(f, STARTER_X0, 0.0, 50.0, 0.1)
    assert xs[-1] == pytest.approx(STARTER_XF, rel=1e-9)


def test_j2_nodal_regression_over_one_day():
    """RAAN drift of a 400 km, 51.6 deg orbit against dOmega/dt = -1.5 n J2 (R/p)^2 cos(i)."""
    r, inc = R_EARTH + 400e3, math.radians(51.6)
    v = math.sqrt(MU_EARTH / r)
    x0 = np.array([r, 0, 0, 0, v * math.cos(inc), v * math.sin(inc), 1000.0])
    f = spherical(Vehicle(), lambda t, x: np.zeros(3), j2=True)
    _, xs = propagate(f, x0, 0.0, 86_400.0, dt=20.0)
    h = np.cross(xs[:, :3], xs[:, 3:6])                       # orbit normal
    raan = np.unwrap(np.arctan2(h[:, 0], -h[:, 1]))
    n = math.sqrt(MU_EARTH / r**3)                            # mean motion
    expected = -1.5 * n * J2_EARTH * (R_EARTH / r) ** 2 * math.cos(inc) * 86_400.0
    assert raan[-1] - raan[0] == pytest.approx(expected, rel=0.02)


def test_rotation_changes_drag_only_inside_the_atmosphere():
    control = lambda t, x: np.zeros(3)                        # noqa: E731
    still = spherical(Vehicle(), control)
    turning = spherical(Vehicle(), control, omega=OMEGA_EARTH)
    low = np.array([R_EARTH + 10e3, 0, 0, 0, 300.0, 0, 30_000.0])
    high = np.array([R_EARTH + 100e3, 0, 0, 0, 300.0, 0, 30_000.0])
    assert not np.allclose(still(0.0, low), turning(0.0, low))
    assert np.array_equal(still(0.0, high), turning(0.0, high))


@pytest.mark.parametrize("t_burn", [2.0, 5.0, 10.0])
@pytest.mark.parametrize("thrust", [180e3, 285e3, 390e3, 495e3, 600e3])
def test_rocket_equation_grid(thrust, t_burn):
    veh = Vehicle()
    x0 = np.array([0, 0, 100e3, 0, 0, 0, 30_000.0])
    _, xs = propagate(flat(veh, lambda t, x: np.array([0.0, 0.0, thrust])), x0, 0.0, t_burn, 0.02)
    mf = 30_000.0 - thrust * t_burn / (veh.isp * G0)
    assert xs[-1, 6] == pytest.approx(mf, rel=1e-9)
    assert xs[-1, 5] == pytest.approx(veh.isp * G0 * math.log(30_000.0 / mf) - G0 * t_burn, rel=1e-8)


@pytest.mark.parametrize("perigee_km,apogee_km", [(200, 200), (400, 400), (1000, 1000),
                                                  (200, 2000), (400, 10_000)])
def test_energy_conserved_for_five_orbits(perigee_km, apogee_km):
    rp, ra = R_EARTH + 1e3 * perigee_km, R_EARTH + 1e3 * apogee_km
    a = 0.5 * (rp + ra)
    vp = math.sqrt(MU_EARTH * (2.0 / rp - 1.0 / a))           # vis-viva at perigee
    period = 2.0 * math.pi * math.sqrt(a**3 / MU_EARTH)       # Kepler's third law
    x0 = np.array([rp, 0, 0, 0, vp, 0, 1000.0])
    _, xs = propagate(spherical(Vehicle(), lambda t, x: np.zeros(3)), x0, 0.0, 5 * period, 5.0)
    assert specific_energy(xs[0]) == pytest.approx(-MU_EARTH / (2.0 * a), rel=1e-12)
    drift = max(abs(specific_energy(x) / specific_energy(xs[0]) - 1.0) for x in xs)
    assert drift < 1e-8
    assert np.linalg.norm(xs[:, :3], axis=1).max() == pytest.approx(ra, rel=1e-5)


def test_rk4_error_is_fourth_order():
    """Halving the step should cut the position error by about 2^4 = 16."""
    r = R_EARTH + 400e3
    v, period = math.sqrt(MU_EARTH / r), 2 * math.pi * math.sqrt(r**3 / MU_EARTH)
    f = spherical(Vehicle(), lambda t, x: np.zeros(3))
    x0 = np.array([r, 0, 0, 0, v, 0, 1000.0])
    err = [np.linalg.norm(propagate(f, x0, 0.0, period, period / n)[1][-1, :3] - x0[:3]) for n in (100, 200)]
    assert 13.0 < err[0] / err[1] < 40.0
