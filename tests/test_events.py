import math
from dataclasses import replace

import numpy as np
import pytest

from gnc import events, frames
from gnc.constants import G0, MU_EARTH, OMEGA_EARTH, R_EARTH
from gnc.dynamics import spherical
from gnc.guidance.entry import EntryConfig, entry_cutoff, entry_trigger, predicted_q
from gnc.vehicle import Vehicle

NO_DRAG = replace(Vehicle(), cd=0.0)
COAST = spherical(NO_DRAG, lambda t, x: np.zeros(3))


def state(alt, vz=0.0, vh=0.0, m=30_000.0):
    """Equatorial state with +x up and +y east."""
    return np.array([R_EARTH + alt, 0.0, 0.0, vz, vh, 0.0, m])


def test_meco_event_hits_the_propellant_target():
    veh = Vehicle()
    f = spherical(veh, lambda t, x: np.array([600e3, 0.0, 0.0]))
    ts, xs, hit = events.propagate_to_event(f, 0.0, state(0.0), events.meco_event(25_000.0), 0.7, 100.0)
    assert hit
    assert xs[-1, 6] == pytest.approx(25_000.0, abs=0.01)
    assert ts[-1] == pytest.approx(5_000.0 * veh.isp * G0 / 600e3, abs=1e-5)     # dm = T t / (Isp g0)


def test_apogee_event_matches_energy_conservation():
    v0 = 1000.0
    _, xs, hit = events.propagate_to_event(COAST, 0.0, state(0.0, vz=v0), events.apogee_event, 1.0, 500.0)
    assert hit
    # v^2 / 2 = mu (1/R - 1/r) at apogee
    r_apogee = 1.0 / (1.0 / R_EARTH - v0**2 / (2.0 * MU_EARTH))
    assert events.altitude(xs[-1]) == pytest.approx(r_apogee - R_EARTH, rel=1e-6)


def test_event_time_does_not_depend_on_step_size():
    times = [events.propagate_to_event(COAST, 0.0, state(5000.0), events.ground_event, dt, 100.0)[0][-1]
             for dt in (0.05, 2.3)]
    assert times[0] == pytest.approx(times[1], abs=1e-4)
    assert times[0] == pytest.approx(math.sqrt(2 * 5000.0 / G0), rel=2e-3)


def test_event_that_never_happens_returns_false():
    ts, _, hit = events.propagate_to_event(COAST, 0.0, state(100.0), lambda t, x: 1.0, 1.0, 2.5)
    assert not hit
    assert ts[-1] == pytest.approx(2.5)


def test_stage_separation_keeps_motion_and_drops_mass():
    x = state(60e3, 900.0, 1500.0, 200_000.0)
    y = events.separate_stage(x, 90_000.0)
    assert np.array_equal(x[:6], y[:6]) and y[6] == 90_000.0
    with pytest.raises(ValueError):
        events.separate_stage(x, 300_000.0)


def test_entry_trigger_altitude_and_q_conditions():
    g = entry_trigger(EntryConfig(start_altitude=40e3, q_limit=80e3, lookahead=10.0), omega=0.0)
    assert g(0.0, state(39e3, vz=100.0)) > 0         # still climbing
    assert g(0.0, state(60e3, vz=-900.0)) > 0        # high and q is low
    assert g(0.0, state(39e3, vz=-900.0)) < 0        # below the start altitude
    fast = state(50e3, vz=-3000.0)                   # above the start altitude, but q is about to spike
    assert predicted_q(fast, 10.0, 0.0) > 80e3
    assert g(0.0, fast) < 0


def test_entry_cutoff_on_speed_or_propellant():
    g = entry_cutoff(EntryConfig(cutoff_speed=450.0), m_floor=40_000.0, omega=0.0)
    assert g(0.0, state(30e3, vz=-600.0, m=50_000.0)) > 0
    assert g(0.0, state(30e3, vz=-449.0, m=50_000.0)) < 0
    assert g(0.0, state(30e3, vz=-600.0, m=39_999.0)) < 0


@pytest.mark.parametrize("theta_deg", [30.0, 45.0, 60.0])
def test_iip_matches_flat_earth_range_without_drag(theta_deg):
    """Short ballistic hop, no drag, no rotation: R = v^2 sin(2 theta) / g."""
    v, th = 300.0, math.radians(theta_deg)
    x = state(0.001, v * math.sin(th), v * math.cos(th))
    ip = events.predict_impact(NO_DRAG, 0.0, x, omega=0.0)
    R = events.surface_distance(ip.r_ecef, np.array([R_EARTH, 0.0, 0.0]))
    assert R == pytest.approx(v**2 * math.sin(2 * th) / G0, rel=0.01)


def test_iip_of_a_vertical_hop_drifts_west_on_a_rotating_earth():
    """Classic Coriolis result for a vertical throw: drift = (4/3) * omega * v^3 / g^2, to the west."""
    v = 500.0
    r, vel = frames.enu_to_eci(np.array([0.0, 0.0, 0.001]), np.array([0.0, 0.0, v]), 0.0, 0.0, 0.0)
    ip = events.predict_impact(NO_DRAG, 0.0, np.concatenate([r, vel, [30_000.0]]), dt=0.5)
    assert ip.r_ecef[1] == pytest.approx(-4.0 / 3.0 * OMEGA_EARTH * v**3 / G0**2, rel=0.02)


def test_drag_shortens_the_iip_range():
    x = state(50e3, 0.0, 1000.0)
    start = np.array([R_EARTH, 0.0, 0.0])
    with_drag = events.surface_distance(events.predict_impact(Vehicle(), 0.0, x, 0.0).r_ecef, start)
    without = events.surface_distance(events.predict_impact(NO_DRAG, 0.0, x, 0.0).r_ecef, start)
    assert with_drag < without


def test_iip_rejects_orbital_states():
    with pytest.raises(RuntimeError):
        events.predict_impact(NO_DRAG, 0.0, state(300e3, 0.0, 7800.0), 0.0, dt=5.0)
