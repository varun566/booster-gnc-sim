"""Boostback guidance: steer the predicted impact point onto the landing zone.

After separation the impact point lies far downrange of the landing zone. Thrust points
horizontally from the impact point toward the landing zone. At first that is against the
horizontal velocity, and it also removes cross-range error caused by Earth rotation.
"""
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from ..constants import OMEGA_EARTH
from ..dynamics import spherical
from ..events import surface_distance
from ..frames import rot_eci_to_ecef
from ..integrate import rk4_step
from ..vehicle import Vehicle


@dataclass(frozen=True)
class BoostbackConfig:
    tolerance: float = 50.0             # m, stop once the impact point is this close to the target
    throttle_down_error: float = 20e3   # m, go to minimum thrust inside this error
    guidance_dt: float = 0.5            # s, time between impact predictions
    min_dt: float = 0.01                # s, finest cutoff timing
    t_max: float = 200.0                # s


def horizontal_direction(t: float, x: np.ndarray, from_ecef: np.ndarray, to_ecef: np.ndarray,
                         omega: float = OMEGA_EARTH) -> np.ndarray:
    """Unit vector (ECI) in the vehicle's local horizontal plane, pointing from one ECEF point to another."""
    d = rot_eci_to_ecef(t, omega).T @ (to_ecef - from_ecef)
    up = x[:3] / np.linalg.norm(x[:3])
    d = d - (d @ up) * up
    return d / np.linalg.norm(d)


def fly_boostback(vehicle: Vehicle, predict: Callable[[float, np.ndarray], np.ndarray],
                  target_ecef: np.ndarray, t: float, x: np.ndarray, m_floor: float,
                  cfg: BoostbackConfig | None = None, omega: float = OMEGA_EARTH) -> dict:
    """Burn until the impact error is within tolerance or stops shrinking.

    `predict(t, x)` returns the ECEF impact point. `m_floor` protects the propellant that later
    burns need. Returns times, states, the error history and the reason for cutoff.
    """
    cfg = cfg or BoostbackConfig()
    ts, xs = [t], [np.asarray(x, float)]
    impact = predict(t, x)
    errors = [surface_distance(impact, target_ecef)]
    h, t_end, reason = cfg.guidance_dt, t + cfg.t_max, "time limit"
    while t < t_end:
        if errors[-1] <= cfg.tolerance:
            reason = "within tolerance"
            break
        if xs[-1][6] <= m_floor:
            reason = "propellant floor"
            break
        d = horizontal_direction(t, xs[-1], impact, target_ecef, omega)
        thrust = vehicle.thrust_min if errors[-1] < cfg.throttle_down_error else vehicle.thrust_max
        f = spherical(vehicle, lambda _t, _x, T=thrust * d: T, omega)
        x_new = rk4_step(f, t, xs[-1], h)
        impact_new = predict(t + h, x_new)
        error = surface_distance(impact_new, target_ecef)
        if error >= errors[-1]:
            # The error stopped shrinking, so this step went past the best cutoff. Discard it and
            # retry with a shorter step until the timing limit is reached.
            if h <= cfg.min_dt:
                reason = "error stopped shrinking"
                break
            h = max(0.5 * h, cfg.min_dt)
            continue
        t += h
        impact = impact_new
        ts.append(t)
        xs.append(x_new)
        errors.append(error)
    return {"t": np.array(ts), "x": np.array(xs), "errors": np.array(errors), "reason": reason}
