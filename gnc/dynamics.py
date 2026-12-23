"""3-DOF translational dynamics with variable mass.

State x = [rx, ry, rz, vx, vy, vz, m].
Two frames are supported:
  * spherical(): inverse-square gravity in an Earth-centered inertial frame (ascent, coast, orbit).
    Earth rotation and J2 are options, off by default.
  * flat(): local east-north-up frame with constant gravity (final landing burn).

`control(t, x)` returns the thrust delivered at the current ambient pressure, in N.
The vehicle model turns that thrust into propellant flow.
"""
import math

import numpy as np

from .atmosphere import GAMMA_AIR, R_AIR, atmosphere
from .constants import G0, J2_EARTH, MU_EARTH, R_EARTH
from .integrate import Control, Dynamics
from .vehicle import Vehicle


def drag_force(vehicle: Vehicle, v_rel: np.ndarray, temperature: float, rho: float) -> np.ndarray:
    """Drag in N, opposite to the air-relative velocity."""
    if rho <= 0.0:
        return np.zeros(3)
    speed = math.sqrt(v_rel @ v_rel)
    mach = speed / math.sqrt(GAMMA_AIR * R_AIR * temperature)   # Mach number, a = sqrt(gamma R T)
    # drag equation: D = 0.5 * rho * V^2 * Cd * A, along -v_rel
    return -0.5 * rho * vehicle.drag_coefficient(mach) * vehicle.area * speed * v_rel


def j2_acceleration(r: np.ndarray) -> np.ndarray:
    """Acceleration from Earth's equatorial bulge (Vallado, J2 perturbation in ECI)."""
    rn = math.sqrt(r @ r)
    s2 = (r[2] / rn) ** 2                                       # sin^2(geocentric latitude)
    k = -1.5 * J2_EARTH * MU_EARTH * R_EARTH**2 / rn**5
    return k * np.array([r[0] * (1.0 - 5.0 * s2), r[1] * (1.0 - 5.0 * s2), r[2] * (3.0 - 5.0 * s2)])


def air_relative_velocity(r: np.ndarray, v: np.ndarray, omega: float) -> np.ndarray:
    """The atmosphere turns with the Earth: v_rel = v - omega x r, with omega along +z."""
    return np.array([v[0] + omega * r[1], v[1] - omega * r[0], v[2]])


def spherical(vehicle: Vehicle, control: Control, omega: float = 0.0, j2: bool = False) -> Dynamics:
    """Inertial-frame dynamics. control(t, x) -> thrust vector in N (inertial frame)."""
    def f(t, x):
        r, v, m = x[:3], x[3:6], x[6]
        rn = math.sqrt(r @ r)
        a = -MU_EARTH * r / rn**3                               # Newtonian gravity: a = -mu r / |r|^3
        if j2:
            a = a + j2_acceleration(r)
        temp, pressure, rho = atmosphere(rn - R_EARTH)
        if rho > 0.0:
            a = a + drag_force(vehicle, air_relative_velocity(r, v, omega), temp, rho) / m
        T = control(t, x)
        a = a + T / m                                           # Newton's second law
        mdot = -vehicle.mass_flow(math.sqrt(T @ T), pressure)   # propellant leaves the vehicle
        return np.concatenate([v, a, [mdot]])
    return f


def flat(vehicle, control, wind=(0.0, 0.0, 0.0), thrust_scale=1.0, isp_scale=1.0, cd_scale=1.0):
    """Landing-burn dynamics. `wind` is air velocity in ENU; scales model dispersions."""
    g = np.array([0.0, 0.0, -G0])
    wind = np.asarray(wind, float)

    def f(t, x):
        r, v, m = x[:3], x[3:6], x[6]
        temp, pressure, rho = atmosphere(r[2])
        drag = cd_scale * drag_force(vehicle, v - wind, temp, rho)
        T = thrust_scale * control(t, x)
        a = g + (T + drag) / m                                  # Newton's second law
        mdot = -vehicle.mass_flow(math.sqrt(T @ T), pressure) / isp_scale
        return np.concatenate([v, a, [mdot]])
    return f


def specific_energy(x):
    """Two-body orbital energy per unit mass: v^2 / 2 - mu / r."""
    r, v = x[:3], x[3:6]
    return 0.5 * v @ v - MU_EARTH / np.linalg.norm(r)
