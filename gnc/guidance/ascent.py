"""Ascent guidance: vertical rise, pitch kick, then a gravity turn at full throttle."""
import math
from dataclasses import dataclass

import numpy as np

from ..atmosphere import atmosphere
from ..constants import OMEGA_EARTH, R_EARTH
from ..dynamics import air_relative_velocity
from ..integrate import Control
from ..vehicle import Vehicle


@dataclass(frozen=True)
class AscentProgram:
    kick_time: float = 10.0         # s, end of the vertical rise
    kick_duration: float = 10.0     # s, how long the tilt is held
    kick_angle_deg: float = 3.0     # deg, thrust tilt from vertical during the kick
    azimuth_deg: float = 90.0       # deg clockwise from north (90 = due east)


def ascent_control(vehicle: Vehicle, program: AscentProgram, omega: float = OMEGA_EARTH) -> Control:
    """Return control(t, x) -> thrust in N, inertial frame."""
    az, kick = math.radians(program.azimuth_deg), math.radians(program.kick_angle_deg)

    def control(t, x):
        r = x[:3]
        rn = np.linalg.norm(r)
        up = r / rn
        if t < program.kick_time:
            d = up
        elif t < program.kick_time + program.kick_duration:
            east = np.cross([0.0, 0.0, 1.0], up)
            east = east / np.linalg.norm(east)
            north = np.cross(up, east)
            downrange = math.sin(az) * east + math.cos(az) * north
            d = math.cos(kick) * up + math.sin(kick) * downrange
        else:
            # Gravity turn: thrust along the air-relative velocity, so angle of attack is zero
            # and gravity alone bends the path over.
            v_rel = air_relative_velocity(r, x[3:6], omega)
            d = v_rel / np.linalg.norm(v_rel)
        return vehicle.full_thrust(atmosphere(rn - R_EARTH)[1]) * d
    return control
