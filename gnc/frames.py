"""Frame conversions: ECI <-> ECEF <-> local east-north-up (ENU).

ECI and ECEF share the +z axis (north pole) and line up at t = 0.
`flattening` defaults to 0 (a sphere of radius R_EARTH), which is the Earth shape the
dynamics use for altitude. Pass WGS84_F to get true geodetic coordinates.
Angles are in radians.
"""
import math

import numpy as np

from .constants import OMEGA_EARTH, R_EARTH


Vectors = tuple[np.ndarray, np.ndarray]     # (position m, velocity m/s)


def rot_eci_to_ecef(t: float, omega: float = OMEGA_EARTH) -> np.ndarray:
    """Rotation about z by the angle the Earth has turned, theta = omega * t."""
    c, s = math.cos(omega * t), math.sin(omega * t)
    return np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])


def eci_to_ecef(r: np.ndarray, v: np.ndarray, t: float, omega: float = OMEGA_EARTH) -> Vectors:
    """Position and Earth-relative velocity in ECEF."""
    R = rot_eci_to_ecef(t, omega)
    w = np.array([0.0, 0.0, omega])
    return R @ r, R @ (v - np.cross(w, r))       # transport theorem: v_rel = v - omega x r


def ecef_to_eci(r: np.ndarray, v: np.ndarray, t: float, omega: float = OMEGA_EARTH) -> Vectors:
    """Inverse of eci_to_ecef."""
    R = rot_eci_to_ecef(t, omega).T
    r_eci = R @ r
    w = np.array([0.0, 0.0, omega])
    return r_eci, R @ v + np.cross(w, r_eci)     # v = v_rel + omega x r


def geodetic_to_ecef(lat: float, lon: float, h: float = 0.0, flattening: float = 0.0) -> np.ndarray:
    e2 = flattening * (2.0 - flattening)                        # eccentricity squared
    n = R_EARTH / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)      # prime vertical radius
    return np.array([(n + h) * math.cos(lat) * math.cos(lon),
                     (n + h) * math.cos(lat) * math.sin(lon),
                     (n * (1.0 - e2) + h) * math.sin(lat)])


def ecef_to_geodetic(r: np.ndarray, flattening: float = 0.0) -> tuple[float, float, float]:
    """Return (lat, lon, h). Fixed-point iteration on latitude, good to sub-millimetre near Earth."""
    e2 = flattening * (2.0 - flattening)
    p = math.hypot(r[0], r[1])
    lon = math.atan2(r[1], r[0])
    lat = math.atan2(r[2], p * (1.0 - e2))
    for _ in range(10):
        n = R_EARTH / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
        lat = math.atan2(r[2] + e2 * n * math.sin(lat), p)
    n = R_EARTH / math.sqrt(1.0 - e2 * math.sin(lat) ** 2)
    # This height formula stays well conditioned at the poles, unlike p / cos(lat) - n.
    h = p * math.cos(lat) + r[2] * math.sin(lat) - n * (1.0 - e2 * math.sin(lat) ** 2)
    return lat, lon, h


def rot_ecef_to_enu(lat: float, lon: float) -> np.ndarray:
    """Rows are the east, north and up unit vectors written in ECEF."""
    sl, cl, so, co = math.sin(lat), math.cos(lat), math.sin(lon), math.cos(lon)
    return np.array([[-so, co, 0.0], [-sl * co, -sl * so, cl], [cl * co, cl * so, sl]])


def eci_to_enu(r: np.ndarray, v: np.ndarray, t: float, lat: float, lon: float,
               omega: float = OMEGA_EARTH, flattening: float = 0.0) -> Vectors:
    """Position and ground-relative velocity in the ENU frame fixed to a site at zero altitude."""
    r_ecef, v_ecef = eci_to_ecef(r, v, t, omega)
    R = rot_ecef_to_enu(lat, lon)
    return R @ (r_ecef - geodetic_to_ecef(lat, lon, 0.0, flattening)), R @ v_ecef


def enu_to_eci(r: np.ndarray, v: np.ndarray, t: float, lat: float, lon: float,
               omega: float = OMEGA_EARTH, flattening: float = 0.0) -> Vectors:
    """Inverse of eci_to_enu."""
    R = rot_ecef_to_enu(lat, lon).T
    return ecef_to_eci(geodetic_to_ecef(lat, lon, 0.0, flattening) + R @ r, R @ v, t, omega)


def launch_site_state(lat: float, lon: float, t: float = 0.0, omega: float = OMEGA_EARTH) -> Vectors:
    """ECI position and velocity of a vehicle at rest on the pad.

    Its velocity is omega x r, the eastward speed of the rotating Earth.
    """
    return enu_to_eci(np.zeros(3), np.zeros(3), t, lat, lon, omega)
