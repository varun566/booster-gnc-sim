import math

import numpy as np
import pytest

from gnc import frames
from gnc.constants import OMEGA_EARTH, R_EARTH, WGS84_F
from gnc.dynamics import air_relative_velocity

LAT, LON = math.radians(30.0), math.radians(-80.0)


def test_eci_ecef_round_trip():
    r, v = np.array([7.0e6, -1.0e6, 2.0e6]), np.array([100.0, 7000.0, -500.0])
    r2, v2 = frames.ecef_to_eci(*frames.eci_to_ecef(r, v, 1234.5), 1234.5)
    assert np.allclose(r2, r, atol=1e-6)
    assert np.allclose(v2, v, atol=1e-9)


def test_eci_enu_round_trip():
    r, v = np.array([400.0, -300.0, 1500.0]), np.array([-20.0, 15.0, -90.0])
    r2, v2 = frames.eci_to_enu(*frames.enu_to_eci(r, v, 432.1, LAT, LON), 432.1, LAT, LON)
    assert np.allclose(r2, r, atol=1e-6)
    assert np.allclose(v2, v, atol=1e-9)


def test_enu_axes_at_equator_and_prime_meridian():
    # At lat = lon = 0: east is +y, north is +z, up is +x.
    assert np.allclose(frames.rot_ecef_to_enu(0.0, 0.0), [[0, 1, 0], [0, 0, 1], [1, 0, 0]], atol=1e-15)


@pytest.mark.parametrize("flattening", [0.0, WGS84_F])
@pytest.mark.parametrize("lat_deg", [-90.0, -33.0, 0.0, 51.6, 90.0])
def test_geodetic_round_trip(lat_deg, flattening):
    r = frames.geodetic_to_ecef(math.radians(lat_deg), LON, 12_345.0, flattening)
    lat, _, h = frames.ecef_to_geodetic(r, flattening)
    assert math.degrees(lat) == pytest.approx(lat_deg, abs=1e-9)
    assert h == pytest.approx(12_345.0, abs=1e-5)


def test_wgs84_polar_radius():
    # Published WGS-84 semi-minor axis: 6356752.3142 m.
    assert frames.geodetic_to_ecef(math.pi / 2, 0.0, 0.0, WGS84_F)[2] == pytest.approx(6356752.3142, abs=1e-3)


def test_vehicle_at_rest_on_pad_corotates():
    """On the pad the air-relative velocity is zero and the inertial speed is omega * R * cos(lat)."""
    for t in (0.0, 5000.0):
        r, v = frames.launch_site_state(LAT, LON, t)
        assert np.linalg.norm(air_relative_velocity(r, v, OMEGA_EARTH)) < 1e-9
        assert np.linalg.norm(v) == pytest.approx(OMEGA_EARTH * R_EARTH * math.cos(LAT), rel=1e-12)
        east = frames.rot_eci_to_ecef(t).T @ frames.rot_ecef_to_enu(LAT, LON)[0]
        assert v @ east == pytest.approx(np.linalg.norm(v), rel=1e-12)
