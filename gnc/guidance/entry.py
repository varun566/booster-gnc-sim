"""Entry-burn guidance: when to light the engines, which way to point, and when to stop."""
from dataclasses import dataclass

import numpy as np

from ..atmosphere import atmosphere, density
from ..constants import G0, OMEGA_EARTH
from ..dynamics import air_relative_velocity, spherical
from ..events import air_speed, altitude, propagate_to_event, vertical_speed
from ..integrate import Control, Event
from ..vehicle import Vehicle


@dataclass(frozen=True)
class EntryConfig:
    start_altitude: float = 40e3        # m, light the engines when descending through this altitude
    q_limit: float = 80e3               # Pa, structural limit on dynamic pressure
    lookahead: float = 10.0             # s, also light if q is predicted to pass the limit this soon
    cutoff_speed: float = 450.0         # m/s, air-relative speed at cutoff


def predicted_q(x: np.ndarray, tau: float, omega: float = OMEGA_EARTH) -> float:
    """Dynamic pressure in Pa after `tau` seconds of free fall, ignoring drag."""
    vz = vertical_speed(x)
    h = altitude(x) + vz * tau - 0.5 * G0 * tau**2       # constant-gravity fall
    speed = air_speed(x, omega) + (G0 * tau if vz < 0.0 else 0.0)
    return 0.5 * density(h) * speed**2


def entry_trigger(cfg: EntryConfig, omega: float = OMEGA_EARTH) -> Event:
    """Event: descending, and either below the start altitude or about to pass the q limit."""
    def event(t, x):
        if vertical_speed(x) >= 0.0:
            return 1.0
        if altitude(x) <= cfg.start_altitude or predicted_q(x, cfg.lookahead, omega) >= cfg.q_limit:
            return -1.0
        return 1.0
    return event


def entry_control(vehicle: Vehicle, omega: float = OMEGA_EARTH) -> Control:
    """Full throttle against the air-relative velocity."""
    def control(t, x):
        v_rel = air_relative_velocity(x[:3], x[3:6], omega)
        return -vehicle.full_thrust(atmosphere(altitude(x))[1]) * v_rel / np.linalg.norm(v_rel)
    return control


def entry_cutoff(cfg: EntryConfig, m_floor: float, omega: float = OMEGA_EARTH) -> Event:
    """Event: target speed reached, or only the landing propellant is left."""
    return lambda t, x: min(air_speed(x, omega) - cfg.cutoff_speed, x[6] - m_floor)


def fly_entry_burn(vehicle: Vehicle, cfg: EntryConfig, t: float, x: np.ndarray, m_floor: float,
                   dt: float, omega: float = OMEGA_EARTH) -> tuple[np.ndarray, np.ndarray]:
    """Returns (times, states). The caller has already coasted to the trigger."""
    f = spherical(vehicle, entry_control(vehicle, omega), omega)
    ts, xs, hit = propagate_to_event(f, t, x, entry_cutoff(cfg, m_floor, omega), dt, t + 200.0)
    if not hit:
        raise RuntimeError("entry burn did not reach its cutoff")
    return ts, xs
