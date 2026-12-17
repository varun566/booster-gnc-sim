import math

import numpy as np
import pytest

from gnc.constants import G0, MU_EARTH, R_EARTH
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
