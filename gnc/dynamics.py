"""3-DOF translational dynamics with variable mass.

State x = [rx, ry, rz, vx, vy, vz, m].
Two frames are supported:
  * spherical(): inverse-square gravity in an Earth-centered inertial frame (ascent, coast, orbit).
  * flat(): local east-north-up frame with constant gravity (final landing burn).
Earth rotation is left out of the prototype and added in the flagship version.
"""
import numpy as np

from .atmosphere import density
from .constants import G0, MU_EARTH, R_EARTH


def spherical(vehicle, control):
    """control(t, x) -> thrust vector in N (inertial frame)."""
    def f(t, x):
        r, v, m = x[:3], x[3:6], x[6]
        rn = np.linalg.norm(r)
        a = -MU_EARTH * r / rn**3
        rho = density(rn - R_EARTH)
        if rho > 0.0:
            vn = np.linalg.norm(v)
            a = a - 0.5 * rho * vehicle.cd * vehicle.area * vn * v / m
        T = control(t, x)
        Tn = np.linalg.norm(T)
        a = a + T / m
        mdot = -Tn / (vehicle.isp * G0)
        return np.concatenate([v, a, [mdot]])
    return f


def flat(vehicle, control, wind=(0.0, 0.0, 0.0), thrust_scale=1.0, isp_scale=1.0, cd_scale=1.0):
    """Landing-burn dynamics. `wind` is air velocity in ENU; scales model dispersions."""
    g = np.array([0.0, 0.0, -G0])
    wind = np.asarray(wind, float)
    def f(t, x):
        r, v, m = x[:3], x[3:6], x[6]
        v_rel = v - wind
        rho = density(max(r[2], 0.0))
        drag = -0.5 * rho * vehicle.cd * cd_scale * vehicle.area * np.linalg.norm(v_rel) * v_rel
        T = thrust_scale * control(t, x)
        a = g + (T + drag) / m
        mdot = -np.linalg.norm(T) / (vehicle.isp * isp_scale * G0)
        return np.concatenate([v, a, [mdot]])
    return f


def specific_energy(x):
    r, v = x[:3], x[3:6]
    return 0.5 * v @ v - MU_EARTH / np.linalg.norm(r)
