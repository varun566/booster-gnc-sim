"""Flight events and the instantaneous impact point (IIP) predictor.

An event is a function g(t, x) that is positive before the event and zero or negative
after it. `propagate_to_event` integrates until g changes sign, then bisects the last
step so the event time does not depend on the step size.
"""
from dataclasses import dataclass

import numpy as np

from .atmosphere import density
from .constants import OMEGA_EARTH, R_EARTH
from .dynamics import air_relative_velocity, spherical
from .frames import rot_eci_to_ecef
from .integrate import Dynamics, Event, rk4_step
from .vehicle import Vehicle


def propagate_to_event(f: Dynamics, t: float, x: np.ndarray, event: Event, dt: float,
                       t_max: float) -> tuple[np.ndarray, np.ndarray, bool]:
    """RK4 until `event(t, x) <= 0` or time `t_max`. Returns (times, states, event_was_reached)."""
    ts, xs = [t], [np.asarray(x, float)]
    if event(t, xs[0]) <= 0.0:
        return np.array(ts), np.array(xs), True
    while t < t_max - 1e-9:
        h = min(dt, t_max - t)
        x_new = rk4_step(f, t, xs[-1], h)
        hit = event(t + h, x_new) <= 0.0
        if hit:
            lo, hi = 0.0, h                       # the event happens between these step sizes
            while hi - lo > 1e-6:
                mid = 0.5 * (lo + hi)
                if event(t + mid, rk4_step(f, t, xs[-1], mid)) <= 0.0:
                    hi = mid
                else:
                    lo = mid
            h = hi
            x_new = rk4_step(f, t, xs[-1], h)
        t += h
        ts.append(t)
        xs.append(x_new)
        if hit:
            return np.array(ts), np.array(xs), True
    return np.array(ts), np.array(xs), False


def altitude(x: np.ndarray) -> float:
    return float(np.linalg.norm(x[:3])) - R_EARTH


def vertical_speed(x: np.ndarray) -> float:
    """Component of velocity along the local up direction."""
    return float(x[:3] @ x[3:6] / np.linalg.norm(x[:3]))


def air_speed(x: np.ndarray, omega: float = OMEGA_EARTH) -> float:
    return float(np.linalg.norm(air_relative_velocity(x[:3], x[3:6], omega)))


def dynamic_pressure(x: np.ndarray, omega: float = OMEGA_EARTH) -> float:
    """q = 0.5 * rho * V^2 in Pa, with V the air-relative speed."""
    return 0.5 * density(altitude(x)) * air_speed(x, omega) ** 2


def meco_event(burnout_mass: float) -> Event:
    """Main engine cutoff when the stack mass reaches the propellant target."""
    return lambda t, x: x[6] - burnout_mass


def apogee_event(t: float, x: np.ndarray) -> float:
    return vertical_speed(x)                      # positive while climbing


def altitude_event(h: float) -> Event:
    """Descending through altitude h."""
    return lambda t, x: altitude(x) - h


def ground_event(t: float, x: np.ndarray) -> float:
    return altitude(x)


def separate_stage(x: np.ndarray, booster_mass: float) -> np.ndarray:
    """Stage separation: position and velocity carry over, mass drops to the booster's own."""
    if booster_mass > x[6]:
        raise ValueError("booster cannot be heavier than the stack")
    return np.concatenate([x[:6], [booster_mass]])


@dataclass(frozen=True)
class ImpactPoint:
    t: float                  # s, time of impact
    r_ecef: np.ndarray        # m, impact position in the Earth-fixed frame


def predict_impact(vehicle: Vehicle, t: float, x: np.ndarray, omega: float = OMEGA_EARTH,
                   dt: float = 1.0, t_max: float = 2000.0) -> ImpactPoint:
    """IIP: where the vehicle lands if every engine stops now. Includes drag and Earth rotation."""
    f = spherical(vehicle, lambda _t, _x: np.zeros(3), omega)
    ts, xs, hit = propagate_to_event(f, t, x, ground_event, dt, t + t_max)
    if not hit:
        raise RuntimeError("no ground impact within t_max (orbital or escaping state)")
    # The pad turns with the Earth during the fall, so the impact is reported in ECEF.
    return ImpactPoint(float(ts[-1]), rot_eci_to_ecef(ts[-1], omega) @ xs[-1, :3])


def surface_distance(a: np.ndarray, b: np.ndarray) -> float:
    """Great-circle distance in m between the directions of two ECEF vectors."""
    return R_EARTH * float(np.arctan2(np.linalg.norm(np.cross(a, b)), a @ b))
